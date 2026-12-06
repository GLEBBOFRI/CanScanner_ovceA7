# Подключение оборудования

В адаптере OBD-II установлены ESP32-C3 SuperMini, преобразователь Mini360 и CAN-трансивер TJA1050. От адаптера к OLED в дефлекторе идут четыре провода. Схема показывает межблочные соединения по монтажным записям и назначению выводов в прошивке. [Пины в исходном коде](../firmware/src/main.c)

## Схема соединений

```mermaid
flowchart TB
    subgraph OBD["Вилка OBD-II"]
        J16["16 · +12 В от бортсети"]
        J45["4 и 5 · GND"]
        J6["6 · CAN-H"]
        J14["14 · CAN-L"]
    end

    subgraph ADAPTER["Корпус адаптера"]
        MINI["Mini360<br/>IN+ / IN− · OUT+ / OUT−"]
        P5["+5 В"]
        GND["Общая земля"]
        CAN["TJA1050<br/>CANH 7 · CANL 6<br/>TXD 1 · RXD 4 · VCC 3 · GND 2<br/>S 8 · LOW, Vref 5 · NC"]
        MCU["ESP32-C3 SuperMini<br/>5V · GND · 3V3<br/>GPIO4 TX · GPIO5 RX<br/>GPIO8 SDA · GPIO9 SCL"]
    end

    subgraph VENT["Дефлектор"]
        OLED["OLED SSD1315 / SSD1306<br/>128×64 · I²C 0x3C<br/>VCC · GND · SDA · SCL"]
    end
    PHONE["iPhone<br/>OctaviaTelemetry"]

    J16 -->|"IN+"| MINI
    J45 --- GND
    MINI -->|"OUT+"| P5
    MINI ---|"IN− / OUT−"| GND
    P5 -->|"VCC · 3"| CAN
    P5 -->|"5V"| MCU
    GND ---|"GND · 2"| CAN
    GND ---|"GND"| MCU
    J6 <-->|"CANH · 7"| CAN
    J14 <-->|"CANL · 6"| CAN
    MCU -->|"GPIO4 → TXD · 1"| CAN
    CAN -->|"RXD · 4 → GPIO5"| MCU
    MCU -->|"3V3 → VCC"| OLED
    GND ---|"GND"| OLED
    MCU <-->|"GPIO8 ↔ SDA"| OLED
    MCU -->|"GPIO9 → SCL"| OLED
    MCU <-.->|"BLE · OCTAVIA-A7-HUD"| PHONE
```

## Питание и CAN

| Откуда | Куда | Назначение |
|---|---|---|
| OBD-II, контакт `16` | Mini360, `IN+` | Питание от бортсети автомобиля |
| OBD-II, контакты `4/5` | Mini360, `IN−` | Земля в жгуте этого адаптера |
| Mini360, `OUT+` | SuperMini, `5V` и TJA1050, `VCC` (вывод 3) | Общая линия 5 В. В монтажных записях на выходе указано 5,13 В |
| Mini360, `OUT−` | SuperMini `GND`, TJA1050 `GND` (вывод 2) и OLED `GND` | Общий минус питания и сигналов |
| OBD-II, контакт `6` | TJA1050, `CANH` (вывод 7) | Высокая линия дифференциальной пары |
| OBD-II, контакт `14` | TJA1050, `CANL` (вывод 6) | Низкая линия дифференциальной пары |
| SuperMini, `GPIO4` | TJA1050, `TXD` (вывод 1) | Передача кадров от контроллера TWAI |
| TJA1050, `RXD` (вывод 4) | SuperMini, `GPIO5` | Приём кадров контроллером TWAI |

На TJA1050 вывод `S` (8) задаёт режим. Для обычного обмена он находится на низком уровне. Вывод `Vref` (5) в этой схеме не задействован. Номера выводов относятся к микросхеме, на готовом модуле ориентиром служат подписи площадок. Вход в автомобильную шину выполнен ответвлением. В монтажных записях указано, что резистор 120 Ом (`121`) на модуле снят. Контроллер работает на 500 кбит/с со стандартными 11-битными идентификаторами. [Распиновка OBD-II для CAN](https://www.ni.com/en/support/documentation/supplemental/18/specifications-for-the-can-obd-ii-cable.html) · [Распиновка TJA1050](https://www.nxp.com/docs/en/data-sheet/TJA1050.pdf)

## Кабель OLED

| Провод | Со стороны адаптера | Со стороны дисплея |
|---|---|---|
| Питание | `3V3` на SuperMini для 3,3-вольтового OLED | `VCC` |
| Земля | Общий `GND` | `GND` |
| Данные I²C | `GPIO8` | `SDA` |
| Тактирование I²C | `GPIO9` | `SCL` |

Дисплей 128×64 обновляется по I²C на частоте 400 кГц. В прошивке задан семибитный адрес `0x3C`. Подписи `VCC`, `GND`, `SDA` и `SCL` сопоставляются на концах кабеля по сигналам. Приложение на iPhone подключается к ESP32 по BLE. [Формат обмена с iPhone](ARCHITECTURE.md#ble)
