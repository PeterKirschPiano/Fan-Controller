# General
A custom fan controller. It is designed to be used with any custom Fan in a Camper Van to deliver air into or out of the Camper van.
## Video + Pictures

<table>
  <tr>
    <td valign="top">
      <img src="media/luefter-top2.jpg" alt="Fertiger Camper Luefter" width="400">
    </td>
    <td valign="top">
      <video src="https://github.com/user-attachments/assets/86c07547-85e8-498a-86d3-217a4a757afe" controls width="400"></video>
    </td>
  </tr>
</table>

## Features
- Inaudible PWM Frequency - 20khz
- Incremental Fan Speed - 0 - 100%
- Directional Change - Rotation direction of the fan can be changed at the press of a button
- Status indication - Flashing LED indicates operation mode
- Manual Mode - Fan stops or starts at the press of a button
- Thermostat Mode - Fan Starts > 20°C Ambient Temperature < Fan Stops
- Custom PCB - centered around the widely available Arduino Nano

## Used Hardware
- Arduino Nano
- DS18B20 Temperature Sensor
- IBT-2 - Motor Driver
- Mini 360 Buck Converter 12v to 5v
  ## System Architecture

```mermaid
flowchart LR
    subgraph Power["Power Supply (Camper 12 V)"]
        Bat["12 V DC Input"]
        Buck["Mini 360 Buck Converter<br/>12 V to 5 V"]
    end

    subgraph Control["Control & Logic"]
        MCU["Arduino Nano (ATmega328P)<br/>Thermostat & 20 kHz PWM"]
        Temp["DS18B20<br/>Temperature Sensor"]
        Input["User Control<br/>Potentiometer / Mode Switch"]
        LED["Status LED<br/>Thermostat Mode Indicator"]
    end

    subgraph Drive["Power Stage"]
        Driver["IBT-2 (BTS7960)<br/>H-Bridge Motor Driver"]
        Fan["12 V Camper Ceiling Fan<br/>80 W max"]
    end

    Bat -->|12 V| Buck
    Bat -->|12 V Power| Driver
    Buck -->|5 V Logic| MCU
    Buck -->|5 V| Temp
    Buck -->|5 V Logic| Driver

    Temp <-->|1-Wire, 4.7 kΩ Pull-up| MCU
    Input --> MCU
    MCU -->|GPIO| LED
    MCU -->|20 kHz PWM + Enable| Driver
    Driver ==>|12 V, max 6.7 A nominal| Fan
```
