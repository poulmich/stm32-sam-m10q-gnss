# stm32-sam-m10q-gnss

An STM32-based GNSS interface for the **u-blox SAM-M10Q** module, developed for a Formula Student vehicle.

The firmware receives NMEA sentences over UART, extracts GNSS position and velocity data, converts the measurements into usable engineering units, and transmits them to the vehicle's CAN network.

## Features

- **GNSS module:** u-blox SAM-M10Q
- **NMEA parsing:** GGA and RMC sentences
- **Position:** Latitude and longitude converted to decimal degrees
- **Velocity:** Speed over ground converted from knots to km/h
- **UART communication:** Interrupt-based byte reception
- **CAN communication:** Transmission of GNSS data using three separate CAN messages
- **Development environment:** STM32 HAL

## System Overview

```text
      u-blox SAM-M10Q
              |
              | UART (9600 baud)
              |
              v
       STM32 Microcontroller
              |
       NMEA Sentence Parsing
          /          \
         v            v
     GGA Parser    RMC Parser
         |            |
         +------+-----+
                |
                v
       GNSS Data Conversion
       - Latitude (degrees)
       - Longitude (degrees)
       - Speed (km/h)
                |
                v
          CAN Interface
                |
       +--------+--------+
       |        |        |
       v        v        v
    CAN ID   CAN ID   CAN ID
     0x7F2    0x7F3    0x7F4
   Latitude Longitude  Speed
```

## Communication Configuration

### UART – GNSS Interface

| Parameter | Configuration |
|---|---|
| Peripheral | USART2 |
| Baud rate | 9600 |
| Word length | 8 bits |
| Stop bits | 1 |
| Parity | None |
| Reception | Interrupt-based |

### CAN – Vehicle Interface

The STM32 transmits latitude, longitude and speed through three standard CAN data frames.

| CAN ID | Data | DLC |
|---|---|---|
| `0x7F2` | Latitude | 4 bytes |
| `0x7F3` | Longitude | 4 bytes |
| `0x7F4` | Speed | 4 bytes |

The current implementation uses:
- Standard 11-bit CAN identifiers.
- Data frames.
- 4-byte payloads.
- Big-endian byte ordering.

### Data Encoding

The current firmware scales the measurements by \(10^7\) before splitting them into four bytes.

\[
\text{Encoded Value} = \text{Measurement} \times 10^7
\]

The four bytes are transmitted most-significant byte first.

**Important:** The receiving ECU must use the same scaling factor and byte ordering when decoding the messages.

## NMEA Parsing

The firmware processes two NMEA sentence types:

### GGA – Global Positioning System Fix Data

Used to extract:
- Latitude
- Latitude direction (North/South)
- Longitude
- Longitude direction (East/West)
- Fix quality

The parser checks the fix quality before updating the position.

### RMC – Recommended Minimum Navigation Information

Used to extract:
- Navigation status
- Latitude and longitude
- Speed over ground

The navigation status is checked to determine whether the position data is valid.

Speed is converted from knots to kilometres per hour:

\[
V_{\text{km/h}} = V_{\text{knots}} \times 1.852
\]

## Software Structure

The main application is implemented in `main.c` and uses STM32 HAL functions.

| Function | Description |
|---|---|
| `nmea_next_field()` | Extracts individual comma-separated NMEA fields |
| `my_atof()` | Converts numeric strings into floating-point values |
| `parse_gga()` | Extracts position and fix-quality information |
| `parse_rmc()` | Extracts position, navigation status and speed |
| `HAL_UART_RxCpltCallback()` | Receives UART data and assembles NMEA sentences |
| `main()` | Initializes peripherals and handles CAN transmission |

## Hardware

- STM32-based custom PCB
- u-blox SAM-M10Q GNSS module
- CAN interface connected to the vehicle's CAN network

## Build and Flash

1. Clone the repository:

   ```bash
   git clone https://github.com/<your-username>/stm32-sam-m10q-gnss.git
   ```

2. Open the STM32 project in **STM32CubeIDE**.

3. Check the MCU selection and peripheral configuration against your custom PCB.

4. Build the project.

5. Flash the firmware to the STM32 board.

6. Connect the SAM-M10Q UART interface and the vehicle CAN network.

## Development Notes

This project was developed as part of the electronics and embedded systems work for a Formula Student vehicle.

The firmware is intended to provide GNSS position and speed information to other vehicle systems through the CAN bus.

**Note:** The current implementation is a development version. CAN data encoding, negative-coordinate handling, NMEA checksum validation and communication reliability should be verified before deployment in a vehicle.
