# ECE 528/L Final Project — Telemetry Rover with Link-Loss Return-to-Start
**CSU Northridge**

**Department of Electrical and Computer Engineering** 

**Daniel Silva Rios** 

---

## 1. Project Overview

### 1.1 Problem Statement

When driving a rover remotely, the whole system depends on the communication link between the controller and the rover. If that link is lost, the rover can be left away from its starting point and in an unknown state, where we don't know if it's still moving, if it has stopped, or how much battery it has left. Without any way to recover on its own, the only option is to physically go and get it.

The goal of this project was to create a rover that can protect itself and come back on its own when the link drops. To do this, the rover needs to be able to detect when it has lost communication, keep track of where it is relative to its starting point, and report its status back to the laptop through live telemetry so we can see what it's doing and diagnose any issues.

### 1.2 Project Goals
- Drive the rover manually from a laptop over Bluetooth.
- Stop on its own when the link is lost, then drive back to the start point autonomously.
- Run Built-In Test (BIT) checks: battery, link, bump, motor stall.
- Stream live telemetry to the laptop and log it to CSV.
- Aim: a simple but complete system:
  - operational functionality (manual and autonomous)
  - built-in test
  - live diagnostics viewing / telemetry and logging

### 1.3 Devices Used
- MSP432P401R LaunchPad on the TI-RSLK MAX chassis
- HC-05 Bluetooth module, Classic SPP, 9600 baud
- Windows laptop C program (gcc in VS Code): keyboard control + telemetry log
- MATLAB for post-test plots (`plot_rover_log.m`)

---

## 2. System Architecture

### 2.1 System Block Diagram

The overall system diagram can be seen in the image below, displaying how the system is set up as a communication between a Laptop Controller and the MSP432 using an HC-05 Bluetooth module using UART serial communication. With this communication link set up, the system communicates commands to the rover and receives telemetry back from it. With the commands, the rover then determines the appropriate action for the peripherals connected. The majority of the peripherals are read data, such as the ADC, Encoders, and Bumper Switches, with the main ones that perform actions being the motor control and the Bluetooth module sending back telemetry data packets.

![System_Diagram](./05%20-%20Presentation/Images/rover-block-diagram.drawio.png)


### 2.2 Software Architecture

The overall architecture for the rover can be seen in the image below. It can essentially be broken into 4 parts. First is the drivers, setting up all the peripherals, initializing their settings, and getting them ready to be used. Second is the Laptop/Controller side, which is where it connects, sends, and receives data to the rover using the `RoverControl_Center.exe` generated from the C source file with the same name, as well as having an analysis of the data from the rover.

Third is the Rover side, where we have the main control as a non-blocking main loop timed with SysTick (`Elapsed_ms`, 1 ms), which is used to initially call `Packet_Poll()` that reads incoming laptop commands, always checking that it receives data within a 300 ms window; otherwise, it determines it lost a connection and begins its Return to Start (RTS) automation.

And last, fourth is the Sensing and Safety side, where as long as the rover deems that it has not lost connection, it executes two groups of actions at differing times. At every 20 ms, it reads the encoders, determines the wheel speed as well as its current position, and determines if it met the criteria for entering its RTS automation, as well as performing its stall motor Built-in Test (BIT) check. That's the first group. The second group of actions occurs every 200 ms, where the battery level of the rover is read, along with its associated BIT, and the construction and sending of 1 complete telemetry data package back to the Laptop.

Through this, there are a few interrupts that are in place to make sure that every data point is captured while not slowing down the system dramatically. There's one for the eUSCI_A2 that fills up the ring buffer, ensuring no data from the laptop/controller is missed. Another for Timer_A3 that ensures we capture the encoder ticks, and lastly one for Port 4, which contains the bumpers that stop the motors completely.

![Software-Architecture](./05%20-%20Presentation/Images/software-architecture.drawio.png)

## 3. Interfaces and Peripherals

The main interfaces and peripherals can be seen in the table below. It provides the pinouts for the overall rover and the link to the actual peripherals used. Most of these can be found in the MSP432 datasheet, with the only ones giving a bit of trouble being the encoders. The MSP432 datasheet provided the functionality of each pin, but we needed to verify which pins the encoders were actually connected to using the RSLK MAX user guide. Additionally, when looking at other resources, it was recommended to use `PRIMASK` / `__disable_irq()` when reading the encoder counts. This briefly pauses interrupts so the encoder ISR cannot update the count in the middle of a read, which guarantees a consistent snapshot of both wheels. This guidance came from the ARM Cortex-M4 core documentation (ARM Generic User Guide, CMSIS), not the MSP432 datasheet.

| Component | MSP432 pin(s) | Peripheral / mode |
|---|---|---|
| HC-05 TXD → MCU RX | P3.2 | eUSCI_A2 UART, 9600 baud |
| HC-05 RXD ← MCU TX | P3.3 | eUSCI_A2 UART, 9600 baud |
| Motor PWM (L / R) | P2.7 / P2.6 | Timer_A0 PWM (TA0.4 / TA0.3) |
| Motor DIR (L / R) | P5.4 / P5.5 | GPIO out |
| Motor SLEEP (L / R) | P3.7 / P3.6 | GPIO out |
| Encoder A (L / R) | P10.5 / P10.4 | Timer_A3 capture (CCR1 / CCR0) |
| Encoder B (L / R) | P5.2 / P5.0 | GPIO in |
| Bump switches 0–5 | P4.0, P4.2, P4.3, P4.5, P4.6, P4.7 | GPIO interrupt |
| Battery sense | P6.0 (A15) | ADC14 |
| RGB LED (state) | P2.0–P2.2 | GPIO out |
| Debug printf | P1.2 / P1.3 | eUSCI_A0 UART, 115200 baud |

**MCU peripherals**
- **eUSCI_A2:** HC-05 Bluetooth link at 9600 baud, 8N1. The RX interrupt stores each incoming byte in a 64-byte ring buffer, and `Packet_Poll()` reads it from the main loop.
- **Timer_A0:** motor PWM in up/down mode from SMCLK/8 (1.5 MHz). CCR0 = 15000 gives a 20 ms period. The duty cycle is capped at 14000 counts (100% command), and CCR3/CCR4 set the right/left duty.
- **SysTick:** 1 ms system tick that increments `Elapsed_ms`. It drives the 20 ms control task (encoders, odometry, RTS, stall BIT) and the 200 ms telemetry task (battery, BIT, telemetry line) in the non-blocking main loop.
- **Timer_A3:** encoder edge capture in continuous mode from SMCLK/8. Each rising edge on Encoder A triggers a capture interrupt, and the ISR reads Encoder B to tell whether the wheel is turning forward or backward before updating the tick count.
- **ADC14:** battery voltage on A15. 14-bit, AVCC (3.3 V) reference, software start, polled, 96-clock sample time, averaged over 10 readings.
- **Port 4 interrupts:** bump switches use internal pull-up resistors and are active low, interrupting on the falling edge when pressed. The ISR stops the motors immediately and sets the Bump BIT.

**External parts**
- **HC-05 module:** classic Bluetooth Serial Port Profile (SPP). It pairs with the laptop using PIN 1234 and shows up as a Windows COM port.
- **Voltage divider:** 33 kΩ (top) / 10 kΩ (bottom), scaling the 9.6 V battery down to about 2.23 V at the ADC node (ratio 0.2326).

---


## 4. Design Choices

### 4.1 Laptop Control

The laptop controller is an executable file that was programmed in C. It takes the keyboard strokes as inputs using the WASD and space keys for the core functionality for controlling the motor direction and stoppage. It also takes additional keys to perform special commands/actions, such as H setting an initial home position, R commanding the rover to enter its RTS mode to go to its home position, M to mute/enable the link/communication connection, and lastly Q being the command to exit the laptop controller C program. 

| Key | Command |
|---|---|
| `W` / `S` | Forward / Back |
| `A` / `D` | Spin Left / Right |
| `Space` | Stop, and Clear a Bumper |
| `H` | Set Home Position |
| `M` | Mute sending (link-loss test) |
| `R` | Manual Return to Start (RTS) |
| `Q` | Quit Rover Control Program |

In short, the C program is set up/works by opening a COM port to connect to the Bluetooth module. The way this is implemented in the program is by calling `CreateFileA("\\\\.\\COM7")`, where we input the COM port that the laptop assigned to the Bluetooth module. Additionally, the code uses `_kbhit()/_getch()` so that keys are not blocking the program as a whole while reading each keystroke. The keystrokes are latching, so one press of the key is remembered until the next keystroke is given. The way the program reads incoming data and writes out commands is by using the `ReadFile`/`WriteFile` functions. The program ultimately uses the `GetTickCount64()`, which is the laptop's internal timer, functioning as a stopwatch whenever the program begins, counting up in milliseconds.  

This is the base functionality for controlling the rover over the Bluetooth connection and sending and receiving data packets. The key press definitions can be seen below in the first code block, where we can see that the robot moves at 50% of its top speed when moving forward, 30% when going backwards, and 20% when turning left or right. During this, the `Send_Packet` is called and constructs the packet using the following format: `[A5 , seq , CMD, Motor1, Motor2, checksum]`. This can be seen in the second code block below. 

**Command Definition in `main()` - (RoverControl_Center.c)**
```c

    // ---- Keyboard Control ----
    int8_t    mute      = 0;        // 1 = don't print sent packets
    int8_t    left      = 0;        // current left wheel command (%)
    int8_t    right     = 0;        // current right wheel command (%)
    int       send_stop = 0;        // 1 = send one STOP on the next send
    ULONGLONG last_send = 0;
    int       send_home = 0;        // 1 = send one SET_HOME on the next send
    int       send_go_home = 0;     // 1 = send one GO_HOME on the next send

    printf("W/A/S/D = drive | Space = stop | Q = quit | H = set home | R = go home | M = mute (link-loss test) | \n");

    while (1)
    {



        // ---- 1. Keyboard (doesn't wait) ----
        if (_kbhit())                                   // a key is waiting?
        {
            int key = _getch();                         // take it

            if      (key == 'w' || key == 'W') { left =  50; right =  50; }   // forward
            else if (key == 's' || key == 'S') { left = -30; right = -30; }   // backward
            else if (key == 'a' || key == 'A') { left = -20; right =  20; }   // spin left
            else if (key == 'd' || key == 'D') { left =  20; right = -20; }   // spin right
            else if (key == ' ')               { left = 0; right = 0; send_stop = 1; }  // stop
            else if (key == 'q' || key == 'Q') { break; }                     // quit
            else if (key == 'h' || key == 'H') { send_home = 1; }             // set home
            else if (key == 'r' || key == 'R') {left = 0 ; right = 0; send_go_home = 1; } // go home
            else if (key == 'm' || key == 'M') { mute = !mute; }              // toggle mute

            printf("\nKey '%c'  ->  L %d%%  R %d%%\n", key, left, right);
        }



        // --- Send a packet every 100 ms ----
        ULONGLONG now = GetTickCount64();

        if (mute == 0 && now - last_send >= 100)
        {
            last_send = now;

            if (send_stop == 1)                         // Space was pressed: one STOP
            {
                Send_Packet(port, CMD_STOP, 0, 0);
                send_stop = 0;
            }
            else if (send_home == 1)                     // H was pressed: one SET_HOME
            {
                Send_Packet(port, CMD_SET_HOME, 0, 0);
                send_home = 0;
            }
            else if (left != 0 || right != 0)           // moving: keep sending DRIVE
            {
                Send_Packet(port, CMD_DRIVE, left, right);
            }
            else if (send_go_home == 1)                  // R was pressed: one GO_HOME
            {
                Send_Packet(port, CMD_GO_HOME, 0, 0);
                send_go_home = 0;
            }
            else                                        // stopped: just "still here"
            {
                Send_Packet(port, CMD_HEARTBEAT, 0, 0);
            }
        }
```

**Sending a command to the rover — `Send_Packet` (RoverControl_Center.c)**
```c
// -- Send Packet Function --------------------------------------------------
// Builds one 6-byte packet and sends it. Returns 1 if sent, 0 if not.
int Send_Packet(HANDLE port, uint8_t cmd, int8_t arg1, int8_t arg2)
{
    uint8_t packet[6];

    packet[0] = PKT_SYNC;                        // 0xA5 Header for all packets 
    packet[1] = seq;                             // Sequece Number used to see if any packets were lost
    packet[2] = cmd;                             // Type of command being sent (drive, stop, heartbeat)
    packet[3] = (uint8_t)arg1;                   // Motor 1 PWM 
    packet[4] = (uint8_t)arg2;                   // Motor 2 PWM 
    packet[5] = Packet_Checksum(packet, 5);      // XOR of bytes 0-4

    seq = seq + 1;                               // increment sequence number for next packet

    DWORD written = 0;                                                          
    if (!WriteFile(port, packet, 6, &written, NULL) || written != 6)            // Function declartion has the following parameters: (Handle/Port to Write To , Data to Write , How Many Bytes to Write , Bytes Written Already,  Any overlapped data (not used here))
    {
        printf("Send failed (error %lu)\n", GetLastError());
        return 0;
    }

    //printf("Sent: %02X %02X %02X %02X %02X %02X\n",
    //       packet[0], packet[1], packet[2], packet[3], packet[4], packet[5]);
    return 1;
}
```


### 4.2 HC-05 Bluetooth Link and RX Ring Buffer

The actual Bluetooth communications with the rover are done with an HC-05 Bluetooth module that uses the classic Bluetooth simple port profile (SPP) that functions at a 9600 baud rate. This module was chosen since it relatively pairs easily and acts as a Windows COM port, not requiring too much additional setup. 

The module is connected to the eUSCI_A2 and implements a ring buffer for receiving data packets. It uses the ISR to write at the `head` of the ring, moving one place over as each new data byte comes in, while the `main()` loop reads at the `tail` once it gets the chance to read it. The data of the buffer is held there until it wraps around using `& (N-1)`.

A quick analogy on why the ring buffer was used can be thought of like this. Without the buffer, the main loop must wait at the "door" for each byte and loses bytes that arrive together. So by using the ISR, it drops every byte into a "mailbox" and the loop checks when it has time. 

![RingBuffer](./05%20-%20Presentation/Images/RingBuffer.png)

***Troubleshooting that Occurred***

A few problems did arise when trying to implement the HC-05 module. First was figuring out how to detect the module with the Laptop, but it just involved going into the Windows settings and enabling the advanced search feature. After that, the laptop would connect, but the module would not show its LED indicators as if it was connected. So after researching for a while, it was discovered that even though it was being displayed as unconnected, in reality it was, and it only switched status once we actually opened the COM ports to begin communication.

But the main thing that caused a slight change in the project plan was that whenever we abruptly disconnected by toggling the laptop Bluetooth setting on and off, the laptop Bluetooth driver would corrupt and not allow the laptop to reconnect. The fix for this was to restart the laptop, reinstall the Bluetooth driver, and re-add the COM port to it manually. Therefore, instead of testing the link being lost by toggling the Bluetooth setting, we implemented a mute keyboard command using the `M` key for quick testing, and exiting out of the control program entirely for a true link-lost test.  


### 4.3 Packet Format and Heartbeat

As for the actual format of the data being sent from the laptop controller to the rover, it follows the following 6-byte frame: 

- `A5 · SEQ · CMD · ARG1 · ARG2 · XOR`

The overall structure can be seen as having a Sync/Header Byte in the beginning, followed by 4 separate data bytes, and ending with a checksum of the data bytes to make sure the data being sent and received can be verified on the receiving end. Below is a table of what each byte's purpose is. 

| Packet Short Name | Packet Name | Packet Description | 
|---|---|---|
|`A5`| Sync/Header| This byte is used to designate the beginning of a new data packet|
|`SEQ`| Sequence Number | This byte is a counter of how many data packets have been sent; it's used to help see if there have been any dropped packets|
|`CMD`| Command Type | This byte is used to tell the rover what command action to follow in terms of the motor control. The following are the available command types: `DRIVE 0x01` `STOP 0x02`  `HEARTBEAT 0x03`  `SET_HOME 0x04`  `GO_HOME 0x05` |
|`ARG1`| Argument 1 (Left Motor Speed) | This byte mainly holds the motor speed value that should be given to the Left Motor|
|`ARG2`| Argument 2 (Right Motor Speed) | This byte mainly holds the motor speed value that should be given to the Right Motor|
|`XOR`| Checksum | This byte is the XOR checksum of all the previous bytes including the `A5` header. It is used to verify the validity of the data packets received | 

So the combination of using the Sync byte and checksum was used to help reject bad or corrupt bytes, while allowing the parser to resync on the `A5` byte to ensure the bytes don't end up being misinterpreted. Additionally, the code was set up to continuously send packets right after each other, so that if there is any time period greater than 300 ms that a packet hasn't been received, it treats it as a loss in communication between the rover and laptop. 


**Checksum — `Packet_Checksum` (Packet.c)**
```c
uint8_t Packet_Checksum(const uint8_t *p, int n)
{
    uint8_t checksum = 0;

    for (int i = 0; i < n; i++)
    {
        checksum = checksum ^ p[i];
    }

    return checksum;
}
```



### 4.4 Telemetry

On the telemetry side of the project, it gathers key variables proceduce by the rover by  and packages them up into a Line format shown below along with a table outlining what each varible represents :

- `$T,ms,Link,Bump,rxOK,rxErr,Vbat_mV,VL,VR,X_mm,Y_mm,Th_deg,RTS_State,BIT*CK`

| Telemetry Short Name | Telemetry Name | Telemetry Description |
|---|---|---|
|`$`| Header | This character is used to designate the beginning of a new telemetry line|
|`T`| Telemetry Tag | This field marks the line as a telemetry message so the laptop knows how to read the fields that follow|
|`ms`| Rover Elapsed Time | This field is the rover's elapsed time since power-up in milliseconds, taken from SysTick (`Elapsed_ms`)|
|`Link`| Link Lost Status | This field shows the status of the Bluetooth link: `1 = Lost` `0 = Connected`|
|`Bump`| Bumper Status | This field shows if any bumper switch is pressed: `1 = Pressed` `0 = Not Pressed`|
|`rxOk`| Valid Messages Received | This field is a running count of valid packets received from the laptop since power-up|
|`rxErr`| Invalid Messages Received | This field is a running count of invalid packets received (checksum failed) since power-up|
|`Vbat_mV`| Battery Voltage | This field is the battery voltage read from the ADC in mV. A reading under 7.2 V at rest sets the Battery Low BIT|
|`VL`| Left Motor Speed | This field is the left wheel speed calculated from the encoder in mm/s. Negative values mean the wheel is turning backwards|
|`VR`| Right Motor Speed | This field is the right wheel speed calculated from the encoder in mm/s. Negative values mean the wheel is turning backwards|
|`X_mm`| X Position | This field is the rover's calculated X position from the encoders in mm, measured from the home position|
|`Y_mm`| Y Position | This field is the rover's calculated Y position from the encoders in mm, measured from the home position|
|`Th_deg`| Heading | This field is the rover's calculated heading from the encoders in degrees, where 0° is the direction the rover faced at the home position|
|`RTS_State`| Return to Start State | This field shows the current state of the Return to Start automation: `0 Off` `1 Rotate` `2 Drive` `3 Arrived`|
|`BIT`| Built-In Test Status | This field is a bitmask of active faults. Values add together when more than one fault is active (e.g., 12 = Link Lost + Right Motor Stall): `16 Bump` `8 Link Lost` `4 Right Motor Stall` `2 Left Motor Stall` `1 Battery Low`|
|`*CK`| Checksum | This field is the checksum of the telemetry line. It is used by `Telem_Valid` on the laptop to verify the validity of the telemetry received|

This telementry data packet is sent from the rover to the laptop every 200ms, and is checked summed that XOR all the characters between `$` and `*`. Once its recived the Laptop verfies it use the excact same XOR checksum and drops any corrupted lines, logging only the lines that parse completely. 

To add additional telemetrry values , the following steps can be used , where in short is requires modifying the `Send_Telementry` function on the rover code, ensuring formated and packet ready to be send over. Followed up by updating the `Telem_Valid` and the `scanf`\ `printf` sections of the `RoverControl_Center.c` on the laptop. 

***Steps for adding a new telemetry field into overall System***

1. **Define the field:** pick a short name, units, and type. Send integers in scaled units (e.g., mV, mm, deg) instead of floats to keep the line short and the format simple.
2. **Rover format string + argument:** add the specifier (e.g., `,%d`) to the `Send_Telementry` format string and the matching argument in the same position. Add new fields at the end, just before `*CK`, so the existing columns don't shift.
3. **Buffer size check:** count the worst-case line length (largest value of every field, minus signs, commas, `*CK`, `\r\n`, and the null terminator). If it no longer fits, increase the buffer (64 → 96 → 128 bytes).
4. **Link budget check:** at 9600 baud (~960 bytes/s) and 5 lines/s, keep each line under ~190 bytes so telemetry stays well below the link limit.
5. **Checksum:** no code change is needed if `*CK` is computed over the whole line. Just confirm the new field falls inside the range the checksum covers.
6. **Laptop `sscanf` count:** add the variable, add its specifier to the `sscanf` format string, and raise the expected field count in `Telem_Valid` (e.g., 13 → 14).
7. **CSV header + `fprintf`:** add the column name to the CSV header and the value to the `fprintf` line, in the same position.
8. **Console print:** add the field to any live `printf` display on the laptop.
9. **Log analysis:** update `plot_rover_log.m` as needed for analysis
10. **Test:** run the rover, then confirm that:
    - the raw line looks correct
    - `Telem_Valid` accepts every line, with no new parse failures
    - the CSV opens with the new column filled in


Addtionally below the `Send_Telementry` and `Telem_Valid` fucntion can be seen as well as the code snipbit that displays how the CSV logging is exectuded. 

**Telemetry generation on the rover — `Send_Telementry` (main.c)**
```c
void Send_Telementry(uint8_t LinkLost_Status,
                     uint16_t BatteryVoltage_mV,
                     int32_t LeftMotor_CurrentSpeed,
                     int32_t RightMotor_CurrentSpeed,
                     long X_position,
                     long Y_position,
                     long Theta_Heading,
                     uint8_t Rover_RTS_State,
                     uint8_t BIT_Status_Word
                     )
{

    char telementry_packet[128] ;

    // Contructing Packert with System Data
    int unchecked_packet_len = snprintf(telementry_packet, sizeof(telementry_packet),
                                        "$T,%lu,%u,%u,%lu,%lu,%u,%ld,%ld,%ld,%ld,%ld,%u,%u",
                                        (unsigned long)Elapsed_ms,
                                        LinkLost_Status,
                                        collision_detected ,
                                        (unsigned long)pkt_stats.ok ,
                                        (unsigned long)pkt_stats.bad_chk,
                                        BatteryVoltage_mV,
                                        (long)LeftMotor_CurrentSpeed,
                                        (long)RightMotor_CurrentSpeed,
                                        X_position,
                                        Y_position,
                                        Theta_Heading,
                                        Rover_RTS_State,
                                        BIT_Status_Word
                                        );


    // Add a checksum to Telementry Packert
    uint8_t checksum = 0;
    for (int i = 1; i < unchecked_packet_len; i++)
    {
        checksum = checksum ^ telementry_packet[i];
    }


    // Adding checksum to  the end of telemnery packet
    snprintf(telementry_packet + unchecked_packet_len, sizeof(telementry_packet) - unchecked_packet_len, "*%02X\r\n", checksum);
    //printf("Sending Telementry \n");
    HC05_UART_OutString(telementry_packet);
}
```

**Telemetry validation on the laptop — `Telem_Valid` (RoverControl_Center.c)**
```c
// -- Telemetry Valid ---------------------------------------------

// A valid telemetry follows Telemnetry ID($T), TimeElapsed(ms), Link Staus(1/0), Bump Status (1/0), Battery Voltage (mV), Left Motor Speed, Right Motor Speed,X Position, Y Position, Theta Heading, RTS State, BIT Stauts WORD, Number of RX Packets Good , Number of RX Packets Bad
//  Shorthand: $T, (ms), (1/0), (1/0), (100), (battery level V), (left motor speed),(right motor speed) , (0), *Checksum
int Telem_Valid(const char *line) 
{
 
    //finding the checksum 
    const char *checksum_ptr = strrchr(line, '*');  // find the last '*' character in the line 

    if (line[0] != '$'|| checksum_ptr == NULL )  // check if the line starts with '$' and or missing the checksum character
    {
        return 0;  // invalid telemetry
    }

    uint8_t checksum = 0;
    for (const char *p = line + 1; p < checksum_ptr; p++)  // calculate the checksum by XORing all characters between '$' and '*'
    {
        checksum = checksum ^ (uint8_t)(*p);
    }

    return checksum == (uint8_t)strtol(checksum_ptr + 1, NULL, 16);  // compare calculated checksum with the provided checksum (converted from hex to decimal)

}
```

**Opening the CSV log — (RoverControl_Center.c, `main`)**
```c
    // ---- Open CSV File for Telemetry Logging ----
    char filename[64];
    time_t now = time(NULL);
    strftime(filename, sizeof(filename), "rover_log_%Y%m%d_%H%M%S.csv", localtime(&now));

    FILE *csv = fopen(filename, "w"); // creating CSV file 

    if (csv != NULL) // Inital header row for CSV file
    {
        fprintf(csv, "LaptopTime(ms),RoverOnTime(ms),Link_Lost(1 True/0 False),Bumper(1 True/0 False),Vbat (mV),Left_MotorSpeed(mm/s),Right_MotorSpeed(mm/s),X_Pos(mm),Y_Pos(mm),Theta_Heading(deg),RTS_State(0 Off/1 Rotate/2 Drive/3 Arrived),BIT_Status(16 Bump| 8 Link| 4 RightStall| 2 LeftStall | 1 BatteryLow),rxOK,rxErr\n");  
        printf("Logging to %s\n", filename);
    }
```



### 4.5 Battery Measurement (ADC)
To measure the rover's battery supply, we use a basic implementation of the ADC14 peripheral. It was set up with the following configuration:

- **Single channel:** single-channel, single-conversion mode. Only one input (A15) is converted, and the result is stored in `ADC14MEM0`.
- **Software start:** each conversion is started in code by setting the start-conversion bit (`ADC14SC`), rather than by a timer trigger.
- **Polled:** the program waits for the conversion-complete flag before reading the result, instead of using an ADC interrupt. This keeps the driver simple, and one conversion only takes a few microseconds.
- **AVCC reference:** the 3.3 V supply is used as the reference, so full scale (16383) equals 3.3 V. Because of this, the accuracy of the reading depends on how stable the 3.3 V rail is.
- **14-bit resolution:** 16384 quantization levels, about 0.20 mV per step at the ADC pin.
- **MODCLK with a 96-clock sample time:** the ADC runs from its internal ~25 MHz module clock, giving a sample window of about 3.8 µs. The longer sample time gives the sample-and-hold capacitor enough time to charge through the divider's high resistance (about 7.7 kΩ, from 33 kΩ in parallel with 10 kΩ).
- **Pin setup:** P6.0 is switched to its analog function (A15) so the digital input circuitry does not affect the reading.

However, the ADC only accepts a voltage range of 0 V to 3.3 V. This meant that we needed to bring the 9.6 V of the battery pack down into that range instead of measuring it directly from the switched battery (VSW) pin. A voltage divider was used to accomplish this, specifically using resistor values of 33 kΩ (top) and 10 kΩ (bottom) to form a 0.2326 ratio. The divider only draws about 0.22 mA from the battery (9.6 V / 43 kΩ). The output node was then fed into P6.0 / A15 (J1.2), since that pin was not being occupied. The image and equation below show the setup.

![VoltageDivider](./05%20-%20Presentation/Images/VoltageDivider.png)

$$\frac{R_{bottom}}{R_{top}+R_{bottom}}=\frac{10k}{33k+10k}=0.2326$$

This ratio converts 9.6 V to 2.23 V, which is within the range of the ADC. It also leaves headroom, since the ADC would only reach its 3.3 V limit at a battery voltage of about 14.2 V. To convert the reading back so that we can correlate the ADC reading to the actual battery voltage, we use the reciprocal of `0.2326`, which gives us a factor of `4.3`. With these two factors, we can go back and forth between the scaled-down values and the true values. To correctly convert the raw ADC values with this scale factor, the following equation was implemented:

$$\text{True Voltage}=\text{raw}\times\frac{\text{Max ADC Voltage}}{\text{ADC Quantization Levels}}\times4.3$$

$$\text{Voltage per Unit}=1\times\frac{3.3}{16384}\times4.3=0.866\text{ mV}$$

Before the voltage value is reported to the rest of the program, it is averaged over 10 readings. This helps cancel out some of the noise and gives a better representation of the true reading. The averaged value is what is sent in telemetry (`Vbat_mV`) and what the Battery Low BIT checks against its 7.2 V at-rest threshold.

**ADC measurement and conversion — `Battery_Read_mV` (Battery_ADC.c)**
```c
// Convert Reads and Converts ADC values to mV

uint16_t Battery_Read_mV(void)
{
    uint32_t sum_VoltReading = 0;


    for (int i= 0 ; i < 10 ; i++)
    {
        sum_VoltReading = sum_VoltReading + Battery_ADC_ReadRaw();  // take in 10 ADC readings
    }


    uint32_t avg_BatteryVoltage_raw = sum_VoltReading/10 ; // Getting average battery voltage form the 10 readings


    // Implementing the following equation:           max ADC voltage            (R1 + R2)
    //                                    raw  *     ------------------     *    ---------
    //                                              Number of ADC levels           R2
    //

    // Tried uint32_t then notice needed more values.

    uint64_t numerator = (uint64_t)avg_BatteryVoltage_raw * ADC_MAX_VOLTS_mV * (RESISTOR_1+RESISTOR_2);
    uint64_t denominator =  (uint64_t)ADC_LEVEL * RESISTOR_2 ;

    uint64_t BatteryVoltage_Reading_mV = numerator/denominator;

return (uint16_t)BatteryVoltage_Reading_mV;

}
```

### 4.6 Odometry (Encoders)

To measure the distance traveled by the rover, as well as the wheel speed, we implemented the built-in encoders with the Timer_A3 peripheral. Timer_A3 captures and counts the rising edges of Channel A, while Channel B is read by the ISR to determine the direction. We calibrated the encoders by running a small test where we pushed the rover 1 meter and read the number of ticks that were captured (1634 ticks). From here, we were able to take 1000 mm and divide it by the number of ticks. This gives a value of 0.612 mm/tick, which is used for the odometry readings that tell us how far the rover has traveled from its initial starting position.

$$\text{mm per tick}=\frac{1000\text{ mm}}{1634\text{ ticks}}=0.612\text{ mm/tick}$$

**Odometry equations used for position and heading** (run every 20 ms, where $W$ = 142 mm is the track width between the wheels):

$$d_L=\Delta\text{ticks}_L\times0.612\qquad d_R=\Delta\text{ticks}_R\times0.612$$

$$d=\frac{d_L+d_R}{2}\qquad\Delta\theta=\frac{d_R-d_L}{W}$$

$$x=x+d\cos\left(\theta+\frac{\Delta\theta}{2}\right)\qquad y=y+d\sin\left(\theta+\frac{\Delta\theta}{2}\right)$$

$$\theta=\theta+\Delta\theta$$

To calculate the wheel speed, we use the basic principle of taking the distance traveled divided by the time it took to get there. In our case, the speed is calculated from the number of current ticks minus the previous ticks, divided by 20 ms, which is the period of the code block that updates the encoder readings. 

**Odometry equation used for velocity:**

$$v=\frac{(\text{ticks}_{now}-\text{ticks}_{prev})\times0.612\text{ mm}}{0.020\text{ s}}\quad[\text{mm/s}]$$

Below is the `Odom_Update` function used, which contains the position calculation from the encoders. 

**Dead-reckoning update — `Odom_Update` (Control.c)**
```c
void Odom_Update(int32_t deltaL_ticks, int32_t deltaR_ticks)
{

    float delta_L = deltaL_ticks * MM_PER_TICK ;
    float delta_R = deltaR_ticks * MM_PER_TICK ;

    float Center_Dist = (delta_L + delta_R)/2.0f ;
    float delta_Theta_Heading = (delta_R - delta_L)/ROVER_WHEEL_WIDTH_MM;

    X_position = X_position + (Center_Dist * cosf(Theta_Heading + delta_Theta_Heading/2));
    Y_position = Y_position + (Center_Dist * sinf(Theta_Heading + delta_Theta_Heading/2));
    Theta_Heading = Theta_Heading + delta_Theta_Heading;

    if (Theta_Heading > PI)
    {

    Theta_Heading = Theta_Heading - 2 * PI ;

    }

    else if (Theta_Heading < -PI)
    {

    Theta_Heading = Theta_Heading + 2 * PI ;

    }

}
```




### 4.7 Return to Start (RTS)

The RTS functionality was implemented in a way that allows it to be entered either automatically when the communication link is lost, or manually by pressing the `R` key, which sends a `GO_HOME` command. Once it enters RTS mode, it works as a state machine that uses the odometry readings as feedback, which can be seen below.

![RTS_OpenLoop](./05%20-%20Presentation/Images/RTS_OpenLoop.png)

The first thing it does is take the current odometry readings and calculate a straight line and the associated heading target so that it can return to the initial starting point. This target is recalculated every 20 ms step as the rover moves.

**Target calculation:**

$$\Delta x=x_{home}-x\qquad\Delta y=y_{home}-y$$

$$\text{Distance to Start}=\sqrt{\Delta x^2+\Delta y^2}$$

$$\theta_{target}=\text{atan2}(\Delta y,\Delta x)$$

$$\text{Heading Error}=\theta_{target}-\theta\quad\text{(wrapped to }\pm180^\circ\text{)}$$

With these values, it begins the first step, which is the ROTATE state, where it spins at 25% speed toward the correct heading until it is within 10 degrees. It then enters the DRIVE state, where it moves at a set speed of 50% toward that heading, and along the way, if the heading deviates from the target heading by more than 20 degrees, it readjusts. Once the encoders and the current odometry readings show that the rover's position is within a 50 mm range, it deems that it has made it to the target, so it enters the ARRIVED state, where it stops the motors and allows the rover to be controlled again if desired.

Within this state machine, if the rover still has or regains a communication link, the user can take over and end the RTS automation prematurely. Additionally, the rover uses the bumpers to stop and detect collisions to prevent any unwanted actions or damage to the rover. It stays stopped until the bump is cleared by pressing the `Space` key. By pressing this key, the rover backs up for 1 second at a speed of 20%, and it then clears the flag that stops the user from regaining control.

---


## 5. Verification and Testing

The main verification and testing method used to verify the functionality of the rover was done by giving the rover predetermined actions and verifying that the resulting outputs and actions were taken, with a majority of them being able to be seen in post-processing of the telemetry data that was logged. This data can then be run through a MATLAB script that extracts and displays the data visually to analyze. This, along with the test notes taken during the tests executed and the video recordings, helped make sure the system was verified.

---
### Test Notes

*Note: All ending positions are the distance from the target only (magnitude) and do not indicate an exact direction or orientation.*

#### Link_Lost_Test Main
**Telemetry Logs:** `04 – Data Analysis/MainFunctionalityTestlogs`

- Set the home position with `H`
- Demonstrated control functionality:
  - `WASD` keys and `Space`
  - Included a bumper trigger and reset
- Emulated a lost link with `M`:
  - Rover began the Return to Start (RTS) automation
  - Tried giving additional commands
  - Rover behaved as expected and did not respond to commands
- Emulated a reconnection of comms:
  - Rover continued with the previous command given (`Space`/stop)
  - User took control, ending RTS
- Moved the rover to a different position
- Re-enabled RTS manually with `R` (no lost link)
  - Rover began the RTS automation again
- Left RTS to finish:
  - Ended approximately 10 cm away from the starting point

#### Link_Lost_Test 1
**Telemetry Logs:** `04 – Data Analysis/MainFunctionalityTestlogs`

- Forgot to set the home position (home defaulted to the power-up position)
- Drove out farther
- Used the mute/lost-link key `M`
- Allowed RTS to finish completely; ended around 10 cm off
- Accidentally left the program running at the home position until it was ended with `Q`, so the log continues past the RTS
- *Both the Main test and this test went up and to the left in terms of overall location in the room*

#### Link_Lost_Test 2
**Telemetry Logs:** `04 – Data Analysis/MainFunctionalityTestlogs`

- Initialized the home position
- Drove to an alternate home position
- Set the new home position
- Drove out approximately 2 meters
- Entered lost link by pressing mute `M`
- Allowed the rover to RTS by itself to the alternate home
  - Measured around 15 cm off target

#### RTS Extended 2 Home
**Telemetry Logs:** `04 – Data Analysis/MainFunctionalityTestlogs`

- Started at the alternate home position
- Drove off to the right; struggled to get up a bump
  - Attempted to push through the load on the motors
- Got up, drove around, and returned to start
  - RTS was manual (`R` key)
  - Returned to the alternate home, ending approximately 20 cm away
- Continued by driving back to the main home position
- Set the home position
- Drove around and triggered multiple collision/bumper sets and resets
- Manually entered RTS
  - Ended approximately 10 cm away from the position

#### RTS Regular
**Telemetry Logs:** `04 – Data Analysis/MainFunctionalityTestlogs`

- Started at the main home position
- Drove up and to the left
- Initiated manual RTS
- Along the way, took control and initiated multiple manual RTS runs
- Ended around 10 cm away from the home position

#### Increased Speed Test 1
**Telemetry Logs:** `04 – Data Analysis/MainFunctionalityTestlogs`

- Started at the main home position
- Drove around and up a ledge to switch to a different carpet terrain
- Got stuck with the wheels still moving
- Finally got up and moved around
- Initiated RTS
  - Ended around 90 cm from the initial home
  - *Possibly due to wheel slippage while stuck: the encoders counted distance the rover never actually traveled*

#### Increased Speed Test 2
**Telemetry Logs:** `04 – Data Analysis/MainFunctionalityTestlogs`

- Started at the alternate home point
- Moved around and initiated RTS
  - Ended around 15 cm from the initial position


#### Results Summary

| Test | Home Position | RTS Trigger | Ending Error |
|---|---|---|---|
| Link_Lost_Test Main | Main | Lost link (`M`) + manual (`R`) | ~10 cm |
| Link_Lost_Test 1 | Not set (power-up position) | Lost link (`M`) | ~10 cm |
| Link_Lost_Test 2 | Alternate | Lost link (`M`) | ~15 cm |
| RTS Extended 2 Home | Alternate → Main | Manual (`R`) | ~20 cm / ~10 cm |
| RTS Regular | Main | Manual (`R`) | ~10 cm |
| Increased Speed Test 1 | Main | RTS (`M`) | ~90 cm (slippage) |
| Increased Speed Test 2 | Alternate | RTS (`R`) | ~15 cm |

---

### 5.1 Telemetry and Odometry

The telemetry and odometry verification came directly from the MATLAB plots generated from the logs and checked against the previously shown test notes. The images below are pulled from the `Link_Lost_Test_Main` log, as well as a `.gif` of the live telemetry being sent for this run.

![Telem](./05%20-%20Presentation/Images/Prsentation-Demo_Telem.gif)

![Odometry_path](./04%20-%20Data%20Analysis/01%20-%20MATLAB%20Plots/Link_Lost_Test_Main/Odometry_path.png)

![imagHeadinge2](./04%20-%20Data%20Analysis/01%20-%20MATLAB%20Plots/Link_Lost_Test_Main/Heading.png)

![imagBattery_voltagee3](./04%20-%20Data%20Analysis/01%20-%20MATLAB%20Plots/Link_Lost_Test_Main/Battery_voltage.png)

![Wheel_speeds](./04%20-%20Data%20Analysis/01%20-%20MATLAB%20Plots/Link_Lost_Test_Main/Wheel_speeds.png)

![RTS](./04%20-%20Data%20Analysis/01%20-%20MATLAB%20Plots/Link_Lost_Test_Main/RTS.png)

![BIT](./04%20-%20Data%20Analysis/01%20-%20MATLAB%20Plots/Link_Lost_Test_Main/BIT_Status.png)

### 5.2 Link Lost and BIT

To check the Built-In Tests (BITs), the following table displays how they were triggered and checked to see if they worked. The criterion for motor stalling is that it is commanded to be moving, but no movement is being calculated for a time period greater than 500 ms. As for the low battery check, it checks in every 200 ms, but only when it's in a stopped position, since while driving, the battery under load drops below the threshold of 7.2 V. The BIT only reports the faults (such as a low battery), while the safety actions that respond to them (stopping the motors or entering RTS) are handled in the main loop.


| BIT check | How it was triggered | Result |
|---|---|---|
| Battery low | Drove batteries down, measured with multimeter (reported 7.12 V, measured 6.85 V) | PASS |
| Link lost | Laptop mute key (M) → rover entered RTS and executed automation | PASS |
| Bump | Pressed each switch → motors stop, release only with Space | PASS |
| Motor stall | Held a wheel while driving → right 5, left 3, both 7 (stall bits 4 / 2 / 4+2, plus Battery Low bit 1 already active) | PASS |
| ADC accuracy | Multimeter at ADC node (reported 7.39 V, 1.70 × 4.3 = 7.31 V) | PASS |

As for the link lost verification, it involved reviewing the telemetry logs along with the test notes to see if the given commands produced the expected results. Below is an annotated image of the Link Lost and RTS subplots of the rover status plots.

![linkLostAnottaed](./05%20-%20Presentation/Images/LinkLost_Verfication.png)


### 5.3 Return to Start

Lastly, to test and verify this functionality, multiple test runs were done and initiated where the rover drove away from a previously marked home set point, and after an indeterminate amount of time, the RTS mode was triggered and executed. Once it "finished" the RTS automation, we measured its final position from the home set point to see how far off the rover got. A run was considered a PASS if the final offset was within 10 cm. Since the rover stops once its odometry says it is within 50 mm of home, any remaining offset comes from odometry drift (wheel slip and small heading errors adding up over the distance driven). The results of these runs can be seen below.

| Run | Trigger | Distance driven (m) | Final offset (cm) | ≤ 10 cm? |
|---|---|---|---|---|
| 1 | R key | 8.2 | ≈10 | PASS |
| 2 | Link loss | 7.2 | ≈10 | PASS |
| 3 | Link loss | 6.2 | ≈15 | FAIL |
| 4 | R key | 4.9 | ≈20 | FAIL |
| 5 | R key | 4.9 | ≈10 | PASS |
| 6 | R key | 4.7 | ≈10 | PASS |
| 7 | R key | 5.9 | ≈15 | FAIL |
| 8* | R key | 9.8 | ≈90 | OUTLIER |

*\*Run 8 (Increased Speed Test 1): the rover got stuck on a ledge with the wheels still spinning, so the encoders counted distance it never actually traveled. This run is treated as an outlier and not counted as a normal RTS result.*

---

## 6. Project Demonstration

The main demonstration video is presented below and can be found as well at `\05 - Presentation\Demo-Video-Overlay-Markers.mp4`. Additionally more recording for the rover test and the same demonstartion viedo can be found at following link:

**Link:** [ECE528_Final_Project_Recordings](https://drive.google.com/drive/folders/13rNkubeCKrtLLUu90-WOjOIYZ878Pobx?usp=sharing) 

---

## 7. Conclusions
- **Results**

  Overall, the main objective of this project of creating a manual control rover with an autonomous return to start when the communications link fails, with live telemetry and data logging to help diagnose and view the status of the rover, was achieved. Across the RTS runs, the rover returned within about 10–20 cm of the home point after driving 4.7–9.8 m (about 2–4% of the distance driven), every link-loss test triggered RTS automatically, and every BIT check passed. This created the foundation of a "complete" system that can eventually be expanded on.


- **Lessons learned**

    Some quick lessons learned through this project have been that test logging and documenting everything being done to the system play a key role in helping develop and troubleshoot issues. At the same time, the project helped introduce and learn a basic implementation of odometry and telemetry features.

- **Limitations**

    There are some limitations with the system, mainly with the RTS feature relying only on encoder odometry for its position and how we keep track of the odometry. We use a dead reckoning technique that can misinterpret wheel slippage and leave the rover well away from the home setpoint. Additionally, since we use a 20 ms speed window, we have a coarse resolution of speed, which can be off by about 30 mm/s (one 0.612 mm tick per 20 ms). The low battery check is also only done while the rover is stopped, the 9600 baud Bluetooth link limits how much telemetry can be sent, and the single-byte XOR checksum cannot catch every corrupted packet.
