# Wiring

| Function | ESP32 pin / interface |
| --- | --- |
| Soil ADC | GPIO34 |
| Rain ADC | GPIO35 |
| DHT11 | GPIO27 |
| MPU-6500 and LCD SDA | GPIO21, shared I2C |
| MPU-6500 and LCD SCL | GPIO22, shared I2C |
| GPS TX to ESP32 RX | GPIO16, UART2, 9600 baud |
| ESP32 TX to A7670C RX | GPIO25, UART1 |
| A7670C TX to ESP32 RX | GPIO26, UART1 |

UART1 defaults to 115200 baud, 8N1, no hardware flow control. Connect common ground. Use the specified separate regulated 5 V 2 A supply for the carrier; verify polarity, startup behavior, current transients and actual carrier UART voltage compatibility before connection. The exact FS-MCore-A7670C V1.2 electrical characteristics have not been verified here. Do not assume module logic voltage from supply voltage. PEN, NET and PWK are unconnected and never configured by firmware. Confirm the physical ESP32 flash capacity and all wiring before energizing.
