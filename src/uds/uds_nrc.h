/**
 * @file uds_nrc.h
 * @brief Complete ISO 14229-1 Negative Response Codes (NRC) Definition
 *        Pure C17 Standard | Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Platform)
 */

#ifndef UDS_NRC_H
#define UDS_NRC_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Negative Response Service Identifier */
#define UDS_SID_NEGATIVE_RESPONSE                      0x7FU

/* Standard ISO 14229-1 Negative Response Codes (Hex values) */
#define UDS_NRC_GENERAL_REJECT                         0x10U
#define UDS_NRC_SERVICE_NOT_SUPPORTED                  0x11U
#define UDS_NRC_SUBFUNCTION_NOT_SUPPORTED              0x12U
#define UDS_NRC_INCORRECT_MESSAGE_LENGTH               0x13U
#define UDS_NRC_INCORRECT_MESSAGE_LENGTH_OR_FORMAT     0x13U
#define UDS_NRC_RESPONSE_TOO_LONG                      0x14U
#define UDS_NRC_BUSY_REPEAT_REQUEST                    0x21U
#define UDS_NRC_CONDITIONS_NOT_CORRECT                 0x22U
#define UDS_NRC_REQUEST_SEQUENCE_ERROR                 0x24U
#define UDS_NRC_NO_RESPONSE_FROM_SUBNET_COMPONENT      0x25U
#define UDS_NRC_FAILURE_PREVENTS_EXECUTION             0x26U
#define UDS_NRC_REQUEST_OUT_OF_RANGE                   0x31U
#define UDS_NRC_SECURITY_ACCESS_DENIED                 0x33U
#define UDS_NRC_INVALID_KEY                            0x35U
#define UDS_NRC_EXCEED_NUMBER_OF_ATTEMPTS              0x36U
#define UDS_NRC_EXCEEDED_NUMBER_OF_ATTEMPTS            0x36U
#define UDS_NRC_REQUIRED_TIME_DELAY_NOT_EXPIRED        0x37U
#define UDS_NRC_UPLOAD_DOWNLOAD_NOT_ACCEPTED           0x70U
#define UDS_NRC_TRANSFER_DATA_SUSPENDED                0x71U
#define UDS_NRC_GENERAL_PROGRAMMING_FAILURE            0x72U
#define UDS_NRC_WRONG_BLOCK_SEQUENCE_COUNTER           0x73U
#define UDS_NRC_RESPONSE_PENDING                       0x78U
#define UDS_NRC_REQUEST_CORRECTLY_RCVD_RESP_PENDING    0x78U
#define UDS_NRC_SUBFUNCTION_NOT_SUPPORTED_IN_SESSION   0x7EU
#define UDS_NRC_SERVICE_NOT_SUPPORTED_IN_SESSION       0x7FU
#define UDS_NRC_RPM_TOO_HIGH                           0x81U
#define UDS_NRC_RPM_TOO_LOW                            0x82U
#define UDS_NRC_ENGINE_IS_RUNNING                      0x83U
#define UDS_NRC_ENGINE_IS_NOT_RUNNING                  0x84U
#define UDS_NRC_ENGINE_RUN_TIME_TOO_LOW                0x85U
#define UDS_NRC_TEMPERATURE_TOO_HIGH                   0x86U
#define UDS_NRC_TEMPERATURE_TOO_LOW                    0x87U
#define UDS_NRC_VEHICLE_SPEED_TOO_HIGH                 0x88U
#define UDS_NRC_VEHICLE_SPEED_TOO_LOW                  0x89U
#define UDS_NRC_THROTTLE_PEDAL_TOO_HIGH                0x8AU
#define UDS_NRC_THROTTLE_PEDAL_TOO_LOW                 0x8BU
#define UDS_NRC_TRANSMISSION_RANGE_NOT_IN_NEUTRAL      0x8CU
#define UDS_NRC_TRANSMISSION_RANGE_NOT_IN_GEAR         0x8DU
#define UDS_NRC_BRAKE_SWITCH_NOT_CLOSED                0x8FU
#define UDS_NRC_SHIFTER_LEVER_NOT_IN_PARK              0x90U
#define UDS_NRC_VOLTAGE_TOO_HIGH                       0x92U
#define UDS_NRC_VOLTAGE_TOO_LOW                        0x93U

/**
 * @brief Type-safe enumeration of Negative Response Codes
 */
typedef enum {
    UDS_NRC_CODE_GENERAL_REJECT                      = 0x10,
    UDS_NRC_CODE_SERVICE_NOT_SUPPORTED               = 0x11,
    UDS_NRC_CODE_SUBFUNCTION_NOT_SUPPORTED           = 0x12,
    UDS_NRC_CODE_INCORRECT_MESSAGE_LENGTH            = 0x13,
    UDS_NRC_CODE_RESPONSE_TOO_LONG                   = 0x14,
    UDS_NRC_CODE_BUSY_REPEAT_REQUEST                 = 0x21,
    UDS_NRC_CODE_CONDITIONS_NOT_CORRECT              = 0x22,
    UDS_NRC_CODE_REQUEST_SEQUENCE_ERROR              = 0x24,
    UDS_NRC_CODE_NO_RESPONSE_FROM_SUBNET_COMPONENT   = 0x25,
    UDS_NRC_CODE_FAILURE_PREVENTS_EXECUTION          = 0x26,
    UDS_NRC_CODE_REQUEST_OUT_OF_RANGE                = 0x31,
    UDS_NRC_CODE_SECURITY_ACCESS_DENIED              = 0x33,
    UDS_NRC_CODE_INVALID_KEY                         = 0x35,
    UDS_NRC_CODE_EXCEED_NUMBER_OF_ATTEMPTS           = 0x36,
    UDS_NRC_CODE_REQUIRED_TIME_DELAY_NOT_EXPIRED     = 0x37,
    UDS_NRC_CODE_UPLOAD_DOWNLOAD_NOT_ACCEPTED        = 0x70,
    UDS_NRC_CODE_TRANSFER_DATA_SUSPENDED             = 0x71,
    UDS_NRC_CODE_GENERAL_PROGRAMMING_FAILURE         = 0x72,
    UDS_NRC_CODE_WRONG_BLOCK_SEQUENCE_COUNTER        = 0x73,
    UDS_NRC_CODE_RESPONSE_PENDING                    = 0x78,
    UDS_NRC_CODE_SUBFUNCTION_NOT_SUPPORTED_IN_SESS   = 0x7E,
    UDS_NRC_CODE_SERVICE_NOT_SUPPORTED_IN_SESS       = 0x7F,
    UDS_NRC_CODE_RPM_TOO_HIGH                        = 0x81,
    UDS_NRC_CODE_RPM_TOO_LOW                         = 0x82,
    UDS_NRC_CODE_ENGINE_IS_RUNNING                   = 0x83,
    UDS_NRC_CODE_ENGINE_IS_NOT_RUNNING               = 0x84,
    UDS_NRC_CODE_ENGINE_RUN_TIME_TOO_LOW             = 0x85,
    UDS_NRC_CODE_TEMPERATURE_TOO_HIGH                = 0x86,
    UDS_NRC_CODE_TEMPERATURE_TOO_LOW                 = 0x87,
    UDS_NRC_CODE_VEHICLE_SPEED_TOO_HIGH              = 0x88,
    UDS_NRC_CODE_VEHICLE_SPEED_TOO_LOW               = 0x89,
    UDS_NRC_CODE_THROTTLE_PEDAL_TOO_HIGH             = 0x8A,
    UDS_NRC_CODE_THROTTLE_PEDAL_TOO_LOW              = 0x8B,
    UDS_NRC_CODE_TRANSMISSION_RANGE_NOT_IN_NEUTRAL   = 0x8C,
    UDS_NRC_CODE_TRANSMISSION_RANGE_NOT_IN_GEAR      = 0x8D,
    UDS_NRC_CODE_BRAKE_SWITCH_NOT_CLOSED             = 0x8F,
    UDS_NRC_CODE_SHIFTER_LEVER_NOT_IN_PARK           = 0x90,
    UDS_NRC_CODE_VOLTAGE_TOO_HIGH                    = 0x92,
    UDS_NRC_CODE_VOLTAGE_TOO_LOW                     = 0x93
} uds_nrc_t;

/**
 * @brief Convert NRC code to standard mnemonic string
 */
static inline const char *uds_nrc_to_string(uint8_t nrc) {
    switch (nrc) {
        case UDS_NRC_GENERAL_REJECT:                   return "GeneralReject";
        case UDS_NRC_SERVICE_NOT_SUPPORTED:            return "ServiceNotSupported";
        case UDS_NRC_SUBFUNCTION_NOT_SUPPORTED:        return "SubFunctionNotSupported";
        case UDS_NRC_INCORRECT_MESSAGE_LENGTH:         return "IncorrectMessageLengthOrInvalidFormat";
        case UDS_NRC_RESPONSE_TOO_LONG:                return "ResponseTooLong";
        case UDS_NRC_BUSY_REPEAT_REQUEST:              return "BusyRepeatRequest";
        case UDS_NRC_CONDITIONS_NOT_CORRECT:           return "ConditionsNotCorrect";
        case UDS_NRC_REQUEST_SEQUENCE_ERROR:           return "RequestSequenceError";
        case UDS_NRC_NO_RESPONSE_FROM_SUBNET_COMPONENT: return "NoResponseFromSubnetComponent";
        case UDS_NRC_FAILURE_PREVENTS_EXECUTION:       return "FailurePreventsExecutionOfRequestedAction";
        case UDS_NRC_REQUEST_OUT_OF_RANGE:             return "RequestOutOfRange";
        case UDS_NRC_SECURITY_ACCESS_DENIED:           return "SecurityAccessDenied";
        case UDS_NRC_INVALID_KEY:                      return "InvalidKey";
        case UDS_NRC_EXCEED_NUMBER_OF_ATTEMPTS:        return "ExceedNumberOfAttempts";
        case UDS_NRC_REQUIRED_TIME_DELAY_NOT_EXPIRED:  return "RequiredTimeDelayNotExpired";
        case UDS_NRC_UPLOAD_DOWNLOAD_NOT_ACCEPTED:     return "UploadDownloadNotAccepted";
        case UDS_NRC_TRANSFER_DATA_SUSPENDED:          return "TransferDataSuspended";
        case UDS_NRC_GENERAL_PROGRAMMING_FAILURE:      return "GeneralProgrammingFailure";
        case UDS_NRC_WRONG_BLOCK_SEQUENCE_COUNTER:     return "WrongBlockSequenceCounter";
        case UDS_NRC_RESPONSE_PENDING:                 return "RequestCorrectlyReceivedResponsePending";
        case UDS_NRC_SUBFUNCTION_NOT_SUPPORTED_IN_SESSION: return "SubFunctionNotSupportedInActiveSession";
        case UDS_NRC_SERVICE_NOT_SUPPORTED_IN_SESSION: return "ServiceNotSupportedInActiveSession";
        case UDS_NRC_RPM_TOO_HIGH:                     return "RpmTooHigh";
        case UDS_NRC_RPM_TOO_LOW:                      return "RpmTooLow";
        case UDS_NRC_ENGINE_IS_RUNNING:                return "EngineIsRunning";
        case UDS_NRC_ENGINE_IS_NOT_RUNNING:            return "EngineIsNotRunning";
        case UDS_NRC_ENGINE_RUN_TIME_TOO_LOW:          return "EngineRunTimeTooLow";
        case UDS_NRC_TEMPERATURE_TOO_HIGH:             return "TemperatureTooHigh";
        case UDS_NRC_TEMPERATURE_TOO_LOW:              return "TemperatureTooLow";
        case UDS_NRC_VEHICLE_SPEED_TOO_HIGH:           return "VehicleSpeedTooHigh";
        case UDS_NRC_VEHICLE_SPEED_TOO_LOW:            return "VehicleSpeedTooLow";
        case UDS_NRC_THROTTLE_PEDAL_TOO_HIGH:          return "ThrottlePedalTooHigh";
        case UDS_NRC_THROTTLE_PEDAL_TOO_LOW:           return "ThrottlePedalTooLow";
        case UDS_NRC_TRANSMISSION_RANGE_NOT_IN_NEUTRAL: return "TransmissionRangeNotInNeutral";
        case UDS_NRC_TRANSMISSION_RANGE_NOT_IN_GEAR:    return "TransmissionRangeNotInGear";
        case UDS_NRC_BRAKE_SWITCH_NOT_CLOSED:          return "BrakeSwitchNotClosed";
        case UDS_NRC_SHIFTER_LEVER_NOT_IN_PARK:        return "ShifterLeverNotInPark";
        case UDS_NRC_VOLTAGE_TOO_HIGH:                 return "VoltageTooHigh";
        case UDS_NRC_VOLTAGE_TOO_LOW:                  return "VoltageTooLow";
        default:                                       return "UnknownNRC";
    }
}

/**
 * @brief Convert NRC code to human-readable explanation
 */
static inline const char *uds_nrc_get_description(uint8_t nrc) {
    switch (nrc) {
        case UDS_NRC_GENERAL_REJECT:
            return "Server action rejected due to general internal fault";
        case UDS_NRC_SERVICE_NOT_SUPPORTED:
            return "Requested Service ID is not recognized or supported by ECU";
        case UDS_NRC_SUBFUNCTION_NOT_SUPPORTED:
            return "Service is supported, but subfunction parameter is invalid";
        case UDS_NRC_INCORRECT_MESSAGE_LENGTH:
            return "Payload length does not match service format requirement";
        case UDS_NRC_RESPONSE_TOO_LONG:
            return "Response payload exceeds transport buffer capacity";
        case UDS_NRC_BUSY_REPEAT_REQUEST:
            return "ECU is temporarily busy servicing a higher-priority task";
        case UDS_NRC_CONDITIONS_NOT_CORRECT:
            return "Vehicle preconditions not met (e.g. engine running during clear)";
        case UDS_NRC_REQUEST_SEQUENCE_ERROR:
            return "Required diagnostic sequence or security state was not executed";
        case UDS_NRC_NO_RESPONSE_FROM_SUBNET_COMPONENT:
            return "Gateway timeout communicating with target slave ECU or sensor";
        case UDS_NRC_FAILURE_PREVENTS_EXECUTION:
            return "Hardware fault in ECU component prevents execution";
        case UDS_NRC_REQUEST_OUT_OF_RANGE:
            return "Requested DID, address, or parameter is out of bounds";
        case UDS_NRC_SECURITY_ACCESS_DENIED:
            return "Requested service or DID requires unlocked security session";
        case UDS_NRC_INVALID_KEY:
            return "Sent security key does not match ECU cryptographic calculation";
        case UDS_NRC_EXCEED_NUMBER_OF_ATTEMPTS:
            return "Security access attempt limit exceeded (lockout active)";
        case UDS_NRC_REQUIRED_TIME_DELAY_NOT_EXPIRED:
            return "Security lockout delay timer has not expired";
        case UDS_NRC_RESPONSE_PENDING:
            return "Request received correctly, server processing (P2* timer started)";
        case UDS_NRC_SUBFUNCTION_NOT_SUPPORTED_IN_SESSION:
            return "Subfunction valid only in other diagnostic session";
        case UDS_NRC_SERVICE_NOT_SUPPORTED_IN_SESSION:
            return "Service valid only in non-default diagnostic session";
        case UDS_NRC_RPM_TOO_HIGH:
            return "Engine RPM exceeds allowable routine threshold";
        case UDS_NRC_RPM_TOO_LOW:
            return "Engine RPM below routine requirement";
        case UDS_NRC_ENGINE_IS_RUNNING:
            return "Routine requires stopped engine (RPM = 0)";
        case UDS_NRC_ENGINE_IS_NOT_RUNNING:
            return "Routine requires running engine";
        case UDS_NRC_TEMPERATURE_TOO_HIGH:
            return "Monitored fluid or component temperature exceeds limit";
        case UDS_NRC_TEMPERATURE_TOO_LOW:
            return "Monitored fluid or component temperature too low";
        case UDS_NRC_VEHICLE_SPEED_TOO_HIGH:
            return "Vehicle speed exceeds safety threshold";
        case UDS_NRC_VEHICLE_SPEED_TOO_LOW:
            return "Vehicle speed below required test threshold";
        case UDS_NRC_VOLTAGE_TOO_HIGH:
            return "System voltage exceeds upper safety limit (> 16.0 V)";
        case UDS_NRC_VOLTAGE_TOO_LOW:
            return "System voltage below minimum threshold (< 10.5 V)";
        default:
            return "Unspecified negative response code";
    }
}

#ifdef __cplusplus
}
#endif

#endif /* UDS_NRC_H */
