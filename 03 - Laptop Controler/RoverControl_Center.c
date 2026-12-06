/*
Used the following tutorial to help create this code:
- https://developer.toradex.com/windows-ce/knowledge-base/how-to-use-uart-on-windows-compact-embedded/
- https://www.educative.io/answers/what-is-conioh-in-c
- https://learn.microsoft.com/en-us/windows/console/creation-of-a-console
- 

*/

#include <windows.h>     // Windows functions: (CreateFileA, WriteFile, ReadFile...)
#include <stdio.h>       // printf
#include <stdint.h>      // uint8_t, int8_t
#include <conio.h>       // Console Functions (kbhit, getch)
#include <time.h>        // time functions 
#include <string.h>      // strrchr
#include <stdlib.h>      // strtol

#define PKT_SYNC       0xA5 
#define CMD_DRIVE      0x01
#define CMD_STOP       0x02
#define CMD_HEARTBEAT  0x03
#define CMD_SET_HOME   0x04
#define CMD_GO_HOME    0x05

static uint8_t seq = 0;  // sequence number, goes up by 1 every packet, to be used by the rover to detect lost packets 

// ============================ Telemetry Functions ============================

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


// -- Parse Telemetry Line -------------------------------------------------
void Handle_Telemetry( const char *line, FILE *csv, ULONGLONG laptop_time)
{


    unsigned long ms,rx_good, rx_bad;
    int link, bump;
    unsigned int vbat_mv ; 
    long left_MotorSpeed, right_MotorSpeed;
    long X_pos, Y_pos, Theta_Heading;
    unsigned int Rover_RTS_State; 
    unsigned int BIT_Status;

    if(!Telem_Valid(line))  // check if the telemetry line is valid
    {
        return;
    }


    if (sscanf(line, "$T,%lu,%d,%d,%lu,%lu,%u,%ld,%ld,%ld,%ld,%ld,%u,%u", 
                                                        &ms, 
                                                        &link, 
                                                        &bump, 
                                                        &rx_good, 
                                                        &rx_bad, 
                                                        &vbat_mv,
                                                        &left_MotorSpeed , 
                                                        &right_MotorSpeed,
                                                        &X_pos,
                                                        &Y_pos,
                                                        &Theta_Heading,
                                                        &Rover_RTS_State,
                                                        &BIT_Status
                                                    ) == 13)  // parse the telemetry line <--- format from Rover



    {
        // Print the telemetry to the console for real-time monitoring 
        printf("\rRobot %7lu ms | Link %-9s | Bumper %-11s | Battery %5.2f V | Left Motor %ld | Right Motor %ld | X Pos %5ld | Y Pos %5ld | Theta %5ld | RTS State %u | BIT Status %u | rxOK %lu | rxErr %lu  ", 
            ms,
            link ? "LOST" : "Connected",
            bump ? "PRESSED" : "NOT PRESSED",
            vbat_mv / 1000.0,
            left_MotorSpeed,
            right_MotorSpeed,
            X_pos,
            Y_pos,
            Theta_Heading,
            Rover_RTS_State,
            BIT_Status,
            rx_good,
            rx_bad
        );
             
        fflush(stdout); 

        if (csv != NULL)
        {
            fprintf(csv, "%llu,%lu,%d,%d,%u,%ld,%ld,%ld,%ld,%ld,%u,%u,%lu,%lu\n", laptop_time, ms, link, bump,vbat_mv, left_MotorSpeed, right_MotorSpeed, X_pos, Y_pos, Theta_Heading,Rover_RTS_State, BIT_Status, rx_good, rx_bad);
        }

    }



}


// ============================ Packet Functions ============================

// -- Checksum Function -----------------------------------------------------
// XOR of n bytes. Must be the same as Packet_Checksum() on the rover. Otherwise check will show wrong all the time 
uint8_t Packet_Checksum(const uint8_t *p, int n)
{
    uint8_t checksum = 0;
    for (int i = 0; i < n; i++)
    {
        checksum = checksum ^ p[i];
    }
    return checksum;
}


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





// ============================ Main Loop ============================

int main(int argc, char *argv[])
{

    // ---- Get the COM port name from the command line, e.g. "COM7" ----
    if (argc < 2)
    {
        printf("Usage: rover_ctl COM7\n");
        return 1;
    }

    // Windows needs the name written as \\.\COM7
    char path[32];
    snprintf(path, sizeof(path), "\\\\.\\%s", argv[1]);





    // ---- Open the port & Configure to be called by 'port' ----
    HANDLE port = CreateFileA(path,
                              GENERIC_READ | GENERIC_WRITE,   // Enable read and write
                              0, NULL,
                              OPEN_EXISTING,                  // port must already exist
                              0, NULL);

    if (port == INVALID_HANDLE_VALUE)
    {
        printf("Could not open %s (error %lu)\n", argv[1], GetLastError());
        return 1;
    }




    // ---- Configure UART Comms setting Like on Rover Set 9600 baud, 8 data bits, no parity, 1 stop bit ----
    DCB settings = {0};
    settings.DCBlength = sizeof(settings);
    GetCommState(port, &settings);          // start from the current settings

    settings.BaudRate = CBR_9600;
    settings.ByteSize = 8;
    settings.Parity   = NOPARITY;
    settings.StopBits = ONESTOPBIT;

    if (!SetCommState(port, &settings))
    {
        printf("Could not set 9600 8N1 (error %lu)\n", GetLastError());
        CloseHandle(port);
        return 1;
    }





    // ----  Make ReadFile return immediately instead of waiting ----
    COMMTIMEOUTS timeouts = {0};
    timeouts.ReadIntervalTimeout       = MAXDWORD;   // "return whatever is there, even nothing"
    timeouts.WriteTotalTimeoutConstant = 500;        // give up on a write after 0.5 s
    SetCommTimeouts(port, &timeouts);

    printf("Connected to %s at 9600 baud\n", argv[1]);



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

    char line[128];
    int line_len = 0; 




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

            if      (key == 'w' || key == 'W') { left =  30; right =  30; }   // forward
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





        // --- Read Telemetry from Rover ----
        char c = 0;
        DWORD recived = 0;

        while (ReadFile(port,&c,1,&recived,NULL) && recived == 1)  // read one byte at a time
        {
            if (c == '\n')  // end of line
            {
                line[line_len] = '\0';
                Handle_Telemetry(line, csv, GetTickCount64());
                line_len = 0;  

            }
            else if (c != '\r' && line_len < (int)sizeof(line) - 1)  // avoid buffer overflow
            {
                line[line_len] = c;
                line_len = line_len + 1 ;  // add character to line buffer
            }
        }

        Sleep(5);
    }

    Send_Packet(port, CMD_STOP, 0, 0);                  // stop the robot before closing
    printf("Quit.\n");

    if(csv != NULL)
    {
        fclose(csv);  // close the CSV file
        printf("\n Saved %s", filename);
    }







    // ---- X. Close the port ----
    CloseHandle(port);
    return 0;
}