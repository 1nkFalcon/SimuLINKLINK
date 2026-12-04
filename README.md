# About SimuLINKLINK
Provided in this repository are the firmware and sample models for usage with the SimuLINKLINK, a system that connects Matlab's SimuLINK to analog control systems using 0-24V input/output signals. 

## Firmware
The firmware is designed to be uploaded to an ESP32 arduino using the arduino IDE, and it uses SPI to connect to external ADCs and DACs. There are 2 macros that configure the interface:

| Macro               | Description                               | Expected Values |
| ------------------- | ----------------------------------------- | --------------- |
| INTERVAL_MS         | The interval (in ms) between input sends. | A positive integer |
| SEND_AFTER_RECEIVE  | Whether data should only be sent after receiving data. | true/false |

## Model Examples
Provided are model examples for quick usage. Note that while the SimuLINKLINK supports up to 8 input channels, some of the sample models don't include all 8 ports as part of the subsystem. More can be added by changing the constant term or the headers.

For the models that use Simulation mode:
- Make sure to configure the correct COMMUNICATION PORT within all SERIAL BLOCKS.
- To address a specific channel, change the header in the "serial send" block to an int from 0-7.

For the models that use SimuLINK Desktop Real Time:
- Configure the serial device to use the proper communication port.
- To address a specific channel, change the constant provided to the serial send block to an int from 0-7.
