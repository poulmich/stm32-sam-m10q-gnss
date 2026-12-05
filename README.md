# STM32 SAM-M10Q GNSS Interface

An STM32-based GNSS interface for the **u-blox SAM-M10Q** module, developed for a Formula Student vehicle.

The firmware receives NMEA sentences over UART, extracts GNSS position and velocity data, converts the measurements into the required formats, and transmits them to the vehicle's CAN bus.

## Features

- **GNSS module:** u-blox SAM-M10Q
- **NMEA parsing:** RMC sentence processing (GGA parser also implemented but currently inactive)
- **Position:** Latitude and longitude converted from NMEA coordinates to decimal degrees
- **Velocity:** Speed over ground converted from knots to km/h
- **UART communication:** Interrupt-based, byte-by-byte reception
- **CAN communication:** Transmission of GNSS data using three separate CAN messages
- **Data encoding:** Signed 32-bit integer representation with a scaling factor of $10^7$
- **Development environment:** STM32 HAL / STM32CubeIDE

## System Overview

```text
          u-blox SAM-M10Q
                  |
                  | UART (9600 baud)
                  |
                  v
          STM32 Microcontroller
                  |
          UART Interrupt Reception
          (One byte at a time)
                  |
                  v
          NMEA Sentence Assembly
                  |
                  v
            RMC Detection
                  |
                  v
             RMC Parser
                  |
          +-------+-------+
          |       |       |
          v       v       v
       Latitude Longitude Speed
          |       |       |
          v       v       v
       Decimal  Decimal  Knots to
       Degrees  Degrees   km/h
          |       |       |
          +-------+-------+
                  |
                  v
           CAN Data Encoding
           (Signed int32 x 10^7)
                  |
                  v
           CAN Transmission
                  |
          +-------+-------+
          |       |       |
          v       v       v
        CAN ID  CAN ID  CAN ID
        0x7F4   0x7F2   0x7F3
         Speed Latitude Longitude
```

## Communication Configuration

### UART – GNSS Interface

The GNSS module communicates with the STM32 through USART2.

| Parameter | Configuration |
|---|---|
| Peripheral | USART2 |
| Baud rate | 9600 |
| Word length | 8 bits |
| Stop bits | 1 |
| Parity | None |
| Reception | Interrupt-based |
| Reception method | One byte at a time |

The firmware uses `HAL_UART_Receive_IT()` to receive individual bytes. The UART receive callback assembles the incoming bytes into complete NMEA sentences, identifying the end of each sentence through the newline character (`\n`).

### CAN – Vehicle Interface

The STM32 transmits latitude, longitude and speed through three separate standard CAN data frames.

| CAN ID | Data | Data type | DLC |
|---|---|---|---|
| `0x7F2` | Latitude | Signed 32-bit integer | 4 bytes |
| `0x7F3` | Longitude | Signed 32-bit integer | 4 bytes |
| `0x7F4` | Speed | Signed 32-bit integer | 4 bytes |

The current implementation uses:

- Standard 11-bit CAN identifiers.
- CAN data frames.
- 4-byte payloads.
- Big-endian byte ordering (most significant byte first).

**CAN peripheral configuration:**

| Parameter | Configuration |
|---|---|
| Peripheral | CAN1 |
| Mode | Normal |
| Prescaler | 4 |
| Synchronization Jump Width | 1 TQ |
| Time Segment 1 | 13 TQ |
| Time Segment 2 | 4 TQ |
| Automatic Retransmission | Disabled |

The actual CAN bitrate depends on the CAN peripheral clock and the configured bit timing.

## Data Encoding

Before transmission, the firmware scales each measurement by $10^7$ and converts it into a signed 32-bit integer.

$$
\text{Encoded Value} = \text{Measurement} \times 10^7
$$

The resulting integer is split into four bytes and transmitted in big-endian order.

For example, the latitude value is encoded as:

```c
int32_t lat_scaled = (int32_t)(latitude * 10000000);

can_lat[0] = (lat_scaled >> 24) & 0xFF;
can_lat[1] = (lat_scaled >> 16) & 0xFF;
can_lat[2] = (lat_scaled >> 8)  & 0xFF;
can_lat[3] =  lat_scaled        & 0xFF;
```

The same encoding procedure is applied to longitude and speed.

**Important:** The receiving ECU must reconstruct the signed 32-bit integer using the same big-endian byte ordering and divide the decoded value by $10^7$ to recover the original measurement.

## NMEA Parsing

The firmware currently processes **RMC (Recommended Minimum Navigation Information)** sentences.

A GGA parser is also implemented, but its invocation is currently commented out in the UART callback.

### RMC – Recommended Minimum Navigation Information

The RMC parser extracts the following fields:

| Field | Description |
|---|---|
| UTC Time | Navigation timestamp |
| Status | Navigation validity (`A` or `V`) |
| Latitude | Latitude in NMEA format |
| Latitude Direction | North (`N`) / South (`S`) |
| Longitude | Longitude in NMEA format |
| Longitude Direction | East (`E`) / West (`W`) |
| Speed over Ground | Velocity in knots |

The firmware checks the navigation status before updating the GNSS measurements. Only sentences with status `A` (valid) are accepted.

#### Coordinate Conversion

NMEA coordinates are represented in degrees and minutes:

- Latitude: `DDMM.MMMM`
- Longitude: `DDDMM.MMMM`

The firmware converts them into decimal degrees using:

$$
\text{Decimal Degrees} =
\text{Degrees} + \frac{\text{Minutes}}{60}
$$

The hemisphere indicator determines the sign of the resulting coordinate:

- `N` and `E`: Positive values.
- `S` and `W`: Negative values.

#### Speed Conversion

The RMC sentence provides speed over ground in knots.

The firmware converts it into kilometres per hour:

$$
V_{\text{km/h}} = V_{\text{knots}} \times 1.852
$$

### GGA – Global Positioning System Fix Data

A separate GGA parser is implemented in the firmware but is currently inactive.

If enabled, it extracts:

- Latitude and longitude.
- Latitude and longitude direction.
- Fix quality.
- Number of satellites.
- Horizontal dilution of precision (HDOP).
- Altitude.

The parser checks the fix quality and ignores sentences with a fix quality of zero.

**Current implementation:** Position data is obtained from the RMC parser. The GGA parser does not currently contribute to the transmitted CAN data.

## Software Structure

The main application is implemented in `main.c` using STM32 HAL functions.

| Function / Variable | Description |
|---|---|
| `nmea_next_field()` | Extracts individual comma-separated NMEA fields |
| `my_atof()` | Converts numeric strings into floating-point values |
| `parse_rmc()` | Extracts and converts position, navigation status and speed |
| `parse_gga()` | Extracts position and fix-quality information (currently inactive) |
| `HAL_UART_RxCpltCallback()` | Receives UART bytes, assembles NMEA sentences and processes RMC messages |
| `HAL_CAN_AddTxMessage()` | Adds CAN messages to the CAN transmit mailboxes |
| `main()` | Initializes peripherals and handles CAN transmission |

### Data Processing and Transmission Flow

The firmware follows two main processing stages:

**1. UART reception and data processing**

- USART2 receives one byte at a time using interrupts.
- Incoming bytes are assembled into an NMEA sentence.
- When a complete sentence is received, the firmware checks whether it contains an RMC message.
- The RMC parser validates the navigation status and extracts the measurements.
- Position and speed are converted into the required units.
- The measurements are encoded into three 4-byte CAN payloads.
- The `can_data_ready` flag indicates that new data is available for transmission.

**2. CAN transmission**

The main application loop checks the `can_data_ready` flag.

When new data is available, the firmware checks whether a CAN transmit mailbox is free and attempts to enqueue the three CAN messages:

1. Speed (`0x7F4`)
2. Latitude (`0x7F2`)
3. Longitude (`0x7F3`)

After the transmission attempts, the `can_data_ready` flag is cleared.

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

3. Verify the MCU selection and peripheral configuration against the custom PCB.

4. Build the project.

5. Flash the firmware to the STM32 board.

6. Connect the SAM-M10Q UART interface and the vehicle CAN network.

## Development Notes

This project was developed as part of the electronics and embedded systems work for a Formula Student vehicle.

The firmware provides GNSS position and speed information to other vehicle systems through the CAN bus, enabling their integration into the vehicle's data acquisition and control architecture.
