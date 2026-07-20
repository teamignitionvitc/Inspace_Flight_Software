/*
 * Ebyte E32 Configuration Checker - ESP32-C3
 * Puts the E32 module into Configuration Mode (M0=1, M1=1)
 * and reads its internal EEPROM register parameters.
 * 
 * Connections:
 *   ESP32-C3 GPIO20 (RX) <--> E32 TXD
 *   ESP32-C3 GPIO21 (TX) <--> E32 RXD
 *   ESP32-C3 GPIO2       <--> E32 M0
 *   ESP32-C3 GPIO0       <--> E32 M1
 *   ESP32-C3 GND         <--> E32 GND
 *   ESP32-C3 3.3V        <--> E32 VCC
 */

#include <Arduino.h>

#define LORA_RX_PIN 20
#define LORA_TX_PIN 21

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== E32 CONFIGURATION CHECKER ===");

    // 1. Force Configuration Mode (M0 = 1, M1 = 1)
    pinMode(2, OUTPUT);
    digitalWrite(2, HIGH);
    pinMode(0, OUTPUT);
    digitalWrite(0, HIGH);
    delay(100); // Allow E32 to switch modes

    // 2. Initialize Hardware UART0 at E32 configuration baudrate (9600)
    Serial0.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
    delay(500);

    Serial.println("Querying E32 module configuration registers...");
    
    // 3. Send the E32 configuration read command (0xC1 0xC1 0xC1)
    uint8_t read_cmd[] = {0xC1, 0xC1, 0xC1};
    Serial0.write(read_cmd, 3);
    Serial0.flush();

    // 4. Wait for response (Expect 6 bytes)
    unsigned long start_time = millis();
    uint8_t response[6];
    int bytes_read = 0;

    while (millis() - start_time < 2000 && bytes_read < 6) {
        if (Serial0.available()) {
            response[bytes_read++] = Serial0.read();
        }
    }

    // 5. Display results
    if (bytes_read == 6) {
        Serial.println("\nE32 CONFIGURATION FOUND:");
        Serial.printf("Raw Bytes  : 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X\r\n", 
                      response[0], response[1], response[2], response[3], response[4], response[5]);
        
        // Decode Baudrate
        int baud_idx = (response[3] >> 5) & 0x07;
        const char* bauds[] = {"1200", "2400", "4800", "9600", "19200", "38400", "57600", "115200"};
        Serial.printf("Baud Rate  : %s bps\r\n", bauds[baud_idx]);

        // Decode Air Data Rate
        int air_idx = response[3] & 0x07;
        const char* airs[] = {"0.3k", "1.2k", "2.4k", "4.8k", "9.6k", "19.2k", "19.2k", "19.2k"};
        Serial.printf("Air Rate   : %s bps\r\n", airs[air_idx]);

        // Decode Frequency Channel
        int channel = response[4];
        float freq = 410.0f + (float)channel;
        Serial.printf("Frequency  : %.1f MHz (Channel: 0x%02X)\r\n", freq, channel);

        // Decode Address
        uint16_t addr = (response[1] << 8) | response[2];
        Serial.printf("Address    : 0x%04X\r\n", addr);

        // Decode Transmit Mode (Fixed vs Transparent)
        bool fixed = (response[5] & (1 << 7)) != 0;
        Serial.printf("TX Mode    : %s\r\n", fixed ? "Fixed Mode (Destination Specific)" : "Transparent Mode (Broadcast)");

        // Decode Transmit Power
        int pwr = response[5] & 0x03;
        const char* pwrs[] = {"20dBm (100mW)", "17dBm (50mW)", "14dBm (25mW)", "10dBm (10mW)"};
        Serial.printf("TX Power   : %s\r\n", pwrs[pwr]);
    } else {
        Serial.printf("\nERROR: No response from E32 module. Bytes read: %d\r\n", bytes_read);
        Serial.println("Check RXD/TXD wiring connections and power supply.");
    }
    Serial.println("=================================");
}

void loop() {
    // Idle
}
