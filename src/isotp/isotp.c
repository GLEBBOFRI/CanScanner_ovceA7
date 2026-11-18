#include "isotp.h"
#include <string.h>

isotp_status_t isotp_init(isotp_link_t *link, uint32_t tx_id, uint32_t rx_id,
                          uint8_t *tx_buf, uint16_t tx_buf_size,
                          uint8_t *rx_buf, uint16_t rx_buf_size) {
    if (!link || !tx_buf || !rx_buf || tx_buf_size == 0 || rx_buf_size == 0) {
        return ISOTP_INVALID_PARAM;
    }

    memset(link, 0, sizeof(*link));

    link->tx_id = tx_id;
    link->rx_id = rx_id;

    link->tx.buf = tx_buf;
    link->tx.buf_size = tx_buf_size;
    link->tx.state = ISOTP_TX_STATE_IDLE;
    link->tx.status = ISOTP_OK;

    link->rx.buf = rx_buf;
    link->rx.buf_size = rx_buf_size;
    link->rx.state = ISOTP_RX_STATE_IDLE;
    link->rx.status = ISOTP_OK;

    /* Default protocol timers conforming to ISO 15765-2 / VAG MQB window */
    link->n_as_us = ISOTP_DEFAULT_N_AS_US;
    link->n_ar_us = ISOTP_DEFAULT_N_AR_US;
    link->n_bs_us = ISOTP_DEFAULT_N_BS_US;
    link->n_br_us = ISOTP_DEFAULT_N_BR_US;
    link->n_cr_us = ISOTP_DEFAULT_N_CR_US;

    link->rx_block_size = 0; /* Default: unlimited block size */
    link->rx_st_min = 0;     /* Default: 0 ms delay */
    link->wft_max = ISOTP_DEFAULT_WFT_MAX;

    return ISOTP_OK;
}

isotp_status_t isotp_send(isotp_link_t *link, const uint8_t *payload, uint16_t length) {
    if (!link || !payload || length == 0 || length > ISOTP_MAX_PAYLOAD) {
        return ISOTP_INVALID_PARAM;
    }

    if (link->tx.state != ISOTP_TX_STATE_IDLE) {
        return ISOTP_BUSY;
    }

    if (length > link->tx.buf_size) {
        return ISOTP_OVERFLOW;
    }

    memcpy(link->tx.buf, payload, length);
    link->tx.len = length;
    link->tx.offset = 0;
    link->tx.sn = 1;
    link->tx.wft_count = 0;
    link->tx.status = ISOTP_BUSY;
    link->tx.last_cf_tx_us = 0;
    link->tx.st_min_us = 0;

    if (length <= 7) {
        link->tx.state = ISOTP_TX_STATE_SEND_SF;
    } else {
        link->tx.state = ISOTP_TX_STATE_SEND_FF;
    }

    return ISOTP_OK;
}

void isotp_on_can_frame(isotp_link_t *link, const can_frame_t *frame) {
    if (!link || !frame || frame->can_dlc == 0) {
        return;
    }

    uint32_t raw_id = can_frame_get_raw_id(frame);
    bool is_functional = (raw_id == ISOTP_ID_FUNCTIONAL);
    if (raw_id != link->rx_id && !is_functional) {
        return; /* Not addressed to this ISO-TP link */
    }

    uint8_t pci = (frame->data[0] >> 4) & 0x0FU;

    /* 1. Flow Control: handled by TX FSM (peer flow-controlling our transmission) */
    if (pci == ISOTP_PCI_FC) {
        if (is_functional) {
            return; /* FC never permitted on functional broadcast */
        }
        if (link->tx.state != ISOTP_TX_STATE_WAIT_FC) {
            return; /* Unsolicited FC ignored */
        }

        uint8_t fs = 0, bs = 0, st_min = 0;
        if (!isotp_unpack_fc(frame, &fs, &bs, &st_min)) {
            link->tx.state = ISOTP_TX_STATE_IDLE;
            link->tx.status = ISOTP_INVALID_PARAM;
            return;
        }

        if (fs == (uint8_t)ISOTP_FS_CTS) {
            link->tx.block_size = bs;
            link->tx.bs_remaining = bs;
            link->tx.st_min_us = isotp_decode_stmin_us(st_min);
            link->tx.wft_count = 0;
            link->tx.last_cf_tx_us = 0; /* Ready for first CF */
            link->tx.state = ISOTP_TX_STATE_SEND_CF;
        } else if (fs == (uint8_t)ISOTP_FS_WAIT) {
            link->tx.wft_count++;
            if (link->tx.wft_count > link->wft_max) {
                link->tx.state = ISOTP_TX_STATE_IDLE;
                link->tx.status = ISOTP_TIMEOUT;
            } else {
                /* Reset N_Bs timer */
                link->tx.timer_start_us = frame->timestamp_us;
            }
        } else if (fs == (uint8_t)ISOTP_FS_OVFLW) {
            link->tx.state = ISOTP_TX_STATE_IDLE;
            link->tx.status = ISOTP_OVERFLOW;
        } else {
            /* Reserved FS */
            link->tx.state = ISOTP_TX_STATE_IDLE;
            link->tx.status = ISOTP_INVALID_PARAM;
        }
        return;
    }

    /* 2. Single Frame: handled by RX FSM */
    if (pci == ISOTP_PCI_SF) {
        uint8_t sf_len = 0;
        uint8_t tmp_payload[8];
        if (!isotp_unpack_sf(frame, tmp_payload, &sf_len)) {
            uint8_t declared_dl = frame->data[0] & 0x0FU;
            if (declared_dl > 0 && frame->can_dlc < (uint8_t)(declared_dl + 1U)) {
                link->rx.status = ISOTP_ERR_TRUNCATED;
            } else {
                link->rx.status = ISOTP_INVALID_PARAM;
            }
            return;
        }

        if (sf_len > link->rx.buf_size) {
            link->rx.status = ISOTP_OVERFLOW;
            return;
        }

        /* Clean preemption: if previous multi-frame reception was ongoing, abort it */
        memcpy(link->rx.buf, tmp_payload, sf_len);
        link->rx.received_len = sf_len;
        link->rx.expected_len = sf_len;
        link->rx.has_data = true;
        link->rx.state = ISOTP_RX_STATE_COMPLETE;
        link->rx.status = ISOTP_OK;
        link->rx.has_pending_fc = false;
        return;
    }

    /* 3. First Frame: handled by RX FSM */
    if (pci == ISOTP_PCI_FF) {
        if (is_functional) {
            /* ISO 15765-4: Multi-frame prohibited on functional ID 0x7DF */
            link->rx.status = ISOTP_INVALID_PARAM;
            return;
        }

        uint16_t total_len = 0;
        uint8_t first_6[6];
        if (!isotp_unpack_ff(frame, &total_len, first_6)) {
            if (frame->can_dlc < 8) {
                link->rx.status = ISOTP_ERR_TRUNCATED;
            } else {
                link->rx.status = ISOTP_INVALID_PARAM;
            }
            return;
        }

        if (total_len > link->rx.buf_size) {
            /* Receiver buffer cannot fit payload -> send FC OVFLW */
            link->rx.has_pending_fc = true;
            link->rx.pending_fc_fs = (uint8_t)ISOTP_FS_OVFLW;
            link->rx.state = ISOTP_RX_STATE_IDLE;
            link->rx.status = ISOTP_OVERFLOW;
            return;
        }

        /* Valid First Frame */
        memcpy(link->rx.buf, first_6, 6);
        link->rx.expected_len = total_len;
        link->rx.received_len = 6;
        link->rx.expected_sn = 1;
        link->rx.bs_counter = 0;
        link->rx.has_data = false;
        link->rx.timer_start_us = frame->timestamp_us;
        link->rx.has_pending_fc = true;
        link->rx.pending_fc_fs = (uint8_t)ISOTP_FS_CTS;
        link->rx.state = ISOTP_RX_STATE_RECV_CF;
        link->rx.status = ISOTP_BUSY;
        return;
    }

    /* 4. Consecutive Frame: handled by RX FSM */
    if (pci == ISOTP_PCI_CF) {
        if (link->rx.state != ISOTP_RX_STATE_RECV_CF) {
            return; /* Ignore unexpected CF */
        }

        uint8_t sn = 0;
        const uint8_t *chunk_data = NULL;
        uint8_t chunk_dlc = 0;
        if (!isotp_unpack_cf(frame, &sn, &chunk_data, &chunk_dlc)) {
            link->rx.state = ISOTP_RX_STATE_IDLE;
            link->rx.status = ISOTP_ERR_TRUNCATED;
            return;
        }

        if (sn != link->rx.expected_sn) {
            /* Out of order / wrong sequence number */
            link->rx.state = ISOTP_RX_STATE_IDLE;
            link->rx.status = ISOTP_WRONG_SN;
            return;
        }

        uint16_t rem = link->rx.expected_len - link->rx.received_len;
        uint8_t to_copy = (rem > 7U) ? 7U : (uint8_t)rem;
        if (chunk_dlc < to_copy) {
            link->rx.state = ISOTP_RX_STATE_IDLE;
            link->rx.status = ISOTP_ERR_TRUNCATED;
            return;
        }

        memcpy(&link->rx.buf[link->rx.received_len], chunk_data, to_copy);
        link->rx.received_len += to_copy;
        link->rx.expected_sn = (link->rx.expected_sn + 1U) & 0x0FU;
        link->rx.timer_start_us = frame->timestamp_us;

        if (link->rx.received_len >= link->rx.expected_len) {
            /* Payload completely received */
            link->rx.has_data = true;
            link->rx.state = ISOTP_RX_STATE_COMPLETE;
            link->rx.status = ISOTP_OK;
            link->rx.has_pending_fc = false;
        } else {
            /* Check BlockSize */
            link->rx.bs_counter++;
            if (link->rx_block_size > 0 && link->rx.bs_counter >= link->rx_block_size) {
                link->rx.bs_counter = 0;
                link->rx.has_pending_fc = true;
                link->rx.pending_fc_fs = (uint8_t)ISOTP_FS_CTS;
            }
        }
        return;
    }
}

void isotp_poll(isotp_link_t *link, uint64_t now_us,
                void (*can_send)(const can_frame_t *frame, void *user_data),
                void *user_data) {
    if (!link) {
        return;
    }

    /* 1. Dispatch any pending Flow Control frame from RX side */
    if (link->rx.has_pending_fc) {
        can_frame_t fc_frame;
        if (isotp_pack_fc(link->tx_id, link->rx.pending_fc_fs, link->rx_block_size, link->rx_st_min, &fc_frame)) {
            fc_frame.timestamp_us = now_us;
            if (can_send) {
                can_send(&fc_frame, user_data);
            }
        }
        link->rx.has_pending_fc = false;
    }

    /* 2. Check RX Consecutive Frame Timeout (N_Cr) */
    if (link->rx.state == ISOTP_RX_STATE_RECV_CF) {
        if (now_us > link->rx.timer_start_us && (now_us - link->rx.timer_start_us) > link->n_cr_us) {
            link->rx.state = ISOTP_RX_STATE_IDLE;
            link->rx.status = ISOTP_TIMEOUT;
        }
    }

    /* 3. Handle TX FSM states */
    switch (link->tx.state) {
        case ISOTP_TX_STATE_SEND_SF: {
            can_frame_t sf_frame;
            if (isotp_pack_sf(link->tx_id, link->tx.buf, (uint8_t)link->tx.len, &sf_frame)) {
                sf_frame.timestamp_us = now_us;
                if (can_send) {
                    can_send(&sf_frame, user_data);
                }
            }
            link->tx.state = ISOTP_TX_STATE_IDLE;
            link->tx.status = ISOTP_OK;
            break;
        }

        case ISOTP_TX_STATE_SEND_FF: {
            can_frame_t ff_frame;
            if (isotp_pack_ff(link->tx_id, link->tx.buf, link->tx.len, &ff_frame)) {
                ff_frame.timestamp_us = now_us;
                if (can_send) {
                    can_send(&ff_frame, user_data);
                }
            }
            link->tx.offset = 6;
            link->tx.sn = 1;
            link->tx.timer_start_us = now_us; /* Start N_Bs timer */
            link->tx.state = ISOTP_TX_STATE_WAIT_FC;
            break;
        }

        case ISOTP_TX_STATE_WAIT_FC: {
            /* Check N_Bs timeout (waiting for Flow Control) */
            if (now_us > link->tx.timer_start_us && (now_us - link->tx.timer_start_us) > link->n_bs_us) {
                link->tx.state = ISOTP_TX_STATE_IDLE;
                link->tx.status = ISOTP_TIMEOUT;
            }
            break;
        }

        case ISOTP_TX_STATE_SEND_CF: {
            /* Check STmin delay between consecutive frames */
            if (link->tx.last_cf_tx_us > 0 && (now_us - link->tx.last_cf_tx_us) < link->tx.st_min_us) {
                break; /* Inter-frame delay has not elapsed */
            }

            uint16_t rem = link->tx.len - link->tx.offset;
            uint8_t chunk = (rem > 7U) ? 7U : (uint8_t)rem;
            can_frame_t cf_frame;
            if (isotp_pack_cf(link->tx_id, &link->tx.buf[link->tx.offset], chunk, link->tx.sn, &cf_frame)) {
                cf_frame.timestamp_us = now_us;
                if (can_send) {
                    can_send(&cf_frame, user_data);
                }
            }

            link->tx.offset += chunk;
            link->tx.sn = (link->tx.sn + 1U) & 0x0FU;
            link->tx.last_cf_tx_us = now_us;

            if (link->tx.offset >= link->tx.len) {
                link->tx.state = ISOTP_TX_STATE_IDLE;
                link->tx.status = ISOTP_OK;
            } else if (link->tx.block_size > 0) {
                link->tx.bs_remaining--;
                if (link->tx.bs_remaining == 0) {
                    /* Block sent, wait for subsequent Flow Control */
                    link->tx.timer_start_us = now_us;
                    link->tx.state = ISOTP_TX_STATE_WAIT_FC;
                }
            }
            break;
        }

        case ISOTP_TX_STATE_IDLE:
        default:
            break;
    }
}

bool isotp_has_rx_data(const isotp_link_t *link) {
    return (link != NULL) && link->rx.has_data;
}

uint16_t isotp_receive(isotp_link_t *link, uint8_t *out_payload, uint16_t max_len) {
    if (!link || !out_payload || max_len == 0 || !link->rx.has_data) {
        return 0;
    }

    uint16_t to_copy = (link->rx.received_len < max_len) ? link->rx.received_len : max_len;
    memcpy(out_payload, link->rx.buf, to_copy);

    link->rx.has_data = false;
    link->rx.state = ISOTP_RX_STATE_IDLE;
    link->rx.status = ISOTP_OK;
    return to_copy;
}

void isotp_reset(isotp_link_t *link) {
    if (!link) {
        return;
    }

    link->tx.state = ISOTP_TX_STATE_IDLE;
    link->tx.status = ISOTP_OK;
    link->tx.offset = 0;
    link->tx.len = 0;
    link->tx.sn = 1;
    link->tx.wft_count = 0;

    link->rx.state = ISOTP_RX_STATE_IDLE;
    link->rx.status = ISOTP_OK;
    link->rx.expected_len = 0;
    link->rx.received_len = 0;
    link->rx.has_data = false;
    link->rx.has_pending_fc = false;
}

isotp_status_t isotp_get_tx_status(const isotp_link_t *link) {
    return link ? link->tx.status : ISOTP_INVALID_PARAM;
}

isotp_status_t isotp_get_rx_status(const isotp_link_t *link) {
    return link ? link->rx.status : ISOTP_INVALID_PARAM;
}

bool isotp_is_tx_idle(const isotp_link_t *link) {
    return (link != NULL) && (link->tx.state == ISOTP_TX_STATE_IDLE);
}

void isotp_set_rx_block_size(isotp_link_t *link, uint8_t block_size) {
    if (link) {
        link->rx_block_size = block_size;
    }
}

void isotp_set_rx_st_min(isotp_link_t *link, uint8_t st_min) {
    if (link) {
        link->rx_st_min = st_min;
    }
}

void isotp_set_wft_max(isotp_link_t *link, uint8_t wft_max) {
    if (link) {
        link->wft_max = wft_max;
    }
}

void isotp_set_timeouts(isotp_link_t *link, uint64_t n_as_us, uint64_t n_ar_us,
                        uint64_t n_bs_us, uint64_t n_br_us, uint64_t n_cr_us) {
    if (link) {
        link->n_as_us = n_as_us;
        link->n_ar_us = n_ar_us;
        link->n_bs_us = n_bs_us;
        link->n_br_us = n_br_us;
        link->n_cr_us = n_cr_us;
    }
}
