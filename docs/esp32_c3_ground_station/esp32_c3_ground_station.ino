/*
 * Ignitia Rocket Ground Station - ESP32-C3 Firmware
 * Decodes telemetry packets from the RP2040 Flight Computer via Ebyte E32 LoRa module
 * 
 * Hardware Connections (ESP32-C3 to E32-433T20D):
 *   ESP32-C3 3.3V   <-->  E32 VCC
 *   ESP32-C3 GND    <-->  E32 GND
 *   ESP32-C3 GPIO20 <-->  E32 TXD (LoRa RX Pin)
 *   ESP32-C3 GPIO21 <-->  E32 RXD (LoRa TX Pin)
 *   E32 M0, M1      <-->  Tied to GND (Sets E32 to Normal Transmit/Receive Mode)
 */

#include <Arduino.h>

// Pins for ESP32-C3 Hardware Serial0 connected to E32
#define LORA_RX_PIN 20
#define LORA_TX_PIN 21
#define LORA_BAUD   9600

// Struct matching the Flight Computer's 43-byte packet format
typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;   // Time since boot
    uint8_t  state;          // FSM State
    float    altitude;       // Kalman altitude (m)
    float    velocity;       // Kalman velocity (m/s)
    float    accel;          // vertical acceleration (g)
    float    roll;           // Orientation Roll (deg)
    float    pitch;          // Orientation Pitch (deg)
    float    yaw;            // Orientation Yaw (deg)
    float    gps_lat;        // GPS Lat
    float    gps_lon;        // GPS Lon
    uint8_t  gps_sats;       // GPS Satellites count
    uint8_t  flags;          // Status flags (bit 0 = armed, bit 1 = deployed)
    uint16_t seq;            // Sequence number
    uint8_t  checksum;       // XOR Checksum
} telemetry_packet_t;

const int PACKET_SIZE = sizeof(telemetry_packet_t);

// Circular Ring Buffer for processing incoming stream
uint8_t ring_buf[512];
int head = 0;
int tail = 0;

void push_byte(uint8_t b) {
    ring_buf[head] = b;
    head = (head + 1) % 512;
}

int available_bytes() {
    return (head - tail + 512) % 512;
}

uint8_t get_byte(int offset) {
    return ring_buf[(tail + offset) % 512];
}

void consume_bytes(int count) {
    tail = (tail + count) % 512;
}

const char* get_state_name(uint8_t state) {
    switch (state) {
        case 0: return "BOOT";
        case 1: return "PAD_IDLE";
        case 2: return "POWERED_ASCENT";
        case 3: return "COAST";
        case 4: return "APOGEE_DETECTED";
        case 5: return "PAYLOAD_SEPARATION";
        case 6: return "DESCENT";
        case 7: return "LANDED";
        case 8: return "SAFE";
        default: return "UNKNOWN";
    }
}

void print_dashboard(const telemetry_packet_t* packet) {
    Serial.println("\r\n=================== FLIGHT TELEMETRY ===================");
    Serial.printf("Time      : %lu ms (Seq: %u)\r\n", packet->timestamp_ms, packet->seq);
    Serial.printf("State     : %s\r\n", get_state_name(packet->state));
    Serial.printf("Armed     : %s\r\n", (packet->flags & (1 << 0)) ? "YES" : "NO");
    Serial.printf("Deployed  : %s\r\n", (packet->flags & (1 << 1)) ? "YES" : "NO");
    Serial.printf("Altitude  : %.2f m\r\n", packet->altitude);
    Serial.printf("Velocity  : %.2f m/s\r\n", packet->velocity);
    Serial.printf("G-Force   : %.2f g\r\n", packet->accel);
    Serial.printf("Attitude  : Roll: %.2f, Pitch: %.2f, Yaw: %.2f\r\n", packet->roll, packet->pitch, packet->yaw);
    if (packet->flags & (1 << 2)) {
        Serial.printf("GPS Lock  : Lat: %.6f, Lon: %.6f (Sats: %u)\r\n", packet->gps_lat, packet->gps_lon, packet->gps_sats);
    } else {
        Serial.println("GPS Lock  : NO FIX");
    }
    Serial.println("========================================================");
}

void setup() {
    // 1. Initialize built-in LED (GPIO8)
    pinMode(8, OUTPUT);
    digitalWrite(8, HIGH); // Turn LED off (active low on ESP32-C3 Super Mini)

    // 2. Initialize USB serial console for PC communication
    Serial.begin(115200);
    delay(1000);
    Serial.println("IGNITIA GROUND STATION - ESP32-C3 ACTIVE");
    Serial.println("Listening for LoRa E32 packets at 9600 baud...");

    // 3. Configure E32 control pins to force transparent Normal Mode (active-high)
    pinMode(2, OUTPUT);
    digitalWrite(2, HIGH); // M0 = 1 (Normal Mode)
    pinMode(0, OUTPUT);
    digitalWrite(0, HIGH); // M1 = 1 (Normal Mode)
    pinMode(10, INPUT);    // AUX

    // 4. Initialize Hardware Serial0 connected to the LoRa module
    Serial0.begin(LORA_BAUD, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
}

// Enable this flag (set to true) to see every single raw byte arriving from the E32 radio module
const bool DEBUG_RAW_RX = true;

void loop() {
    // Monitor E32 AUX pin (GPIO10)
    static int last_aux_state = -1;
    int aux_state = digitalRead(10);
    if (aux_state != last_aux_state) {
        last_aux_state = aux_state;
        Serial.printf("[Debug] E32 AUX Pin changed to: %s\r\n", aux_state == LOW ? "LOW (Wireless RX/TX Active)" : "HIGH (Wireless Idle)");
    }

    // Blink built-in LED (GPIO8) at 1 Hz to show system heartbeat (alive)
    static unsigned long last_blink = 0;
    static bool led_state = false;
    if (millis() - last_blink >= 500) {
        last_blink = millis();
        led_state = !led_state;
        digitalWrite(8, led_state ? LOW : HIGH); // LOW is ON, HIGH is OFF
    }

    // 1. Read incoming bytes from E32 LoRa module into ring buffer
    bool got_bytes = false;
    while (Serial0.available()) {
        uint8_t b = Serial0.read();
        push_byte(b);
        got_bytes = true;

        if (DEBUG_RAW_RX) {
            Serial.printf("[Raw RX] 0x%02X (%c)\r\n", b, (b >= 32 && b <= 126) ? (char)b : '.');
        }
    }
    
    // If bytes were received, hold the LED ON (LOW) briefly to indicate RX activity
    if (got_bytes) {
        digitalWrite(8, LOW); 
    }

    // 2. Process bytes in ring buffer
    while (available_bytes() > 0) {
        uint8_t first_byte = get_byte(0);

        // A. Handle ASCII Event logs (Starting with '$')
        if (first_byte == '$') {
            int newline_idx = -1;
            int count = available_bytes();
            for (int i = 0; i < count; i++) {
                if (get_byte(i) == '\n') {
                    newline_idx = i;
                    break;
                }
            }

            // If we found a full line, print it to console
            if (newline_idx != -1) {
                for (int i = 0; i <= newline_idx; i++) {
                    Serial.write(get_byte(i));
                }
                consume_bytes(newline_idx + 1);
            } else {
                // Wait for the rest of the ASCII line to arrive
                break;
            }
        } 
        // B. Handle Binary Telemetry Packets (42 bytes)
        else {
            if (available_bytes() < PACKET_SIZE) {
                // Wait for a full packet to arrive
                break;
            }

            // Verify XOR checksum
            uint8_t calc_checksum = 0;
            for (int i = 0; i < PACKET_SIZE - 1; i++) {
                calc_checksum ^= get_byte(i);
            }
            uint8_t rx_checksum = get_byte(PACKET_SIZE - 1);

            if (calc_checksum == rx_checksum) {
                // Valid packet framed!
                telemetry_packet_t packet;
                uint8_t* ptr = (uint8_t*)&packet;
                for (int i = 0; i < PACKET_SIZE; i++) {
                    ptr[i] = get_byte(i);
                }
                
                print_dashboard(&packet);
                consume_bytes(PACKET_SIZE);
            } else {
                // Checksum invalid: print debug, skip 1 byte and scan again for frame alignment
                if (DEBUG_RAW_RX) {
                    Serial.printf("[Debug] Potential packet checksum failed. Calculated: 0x%02X, Received: 0x%02X\r\n", 
                                  calc_checksum, rx_checksum);
                }
                consume_bytes(1);
            }
        }
    }

    // 3. Forward PC keyboard inputs to the flight computer via LoRa
    if (Serial.available()) {
        char cmd = Serial.read();
        
        // Forward single character commands ('a', 'd', 't', 'c', 's', 'r', 'p')
        Serial0.write(cmd);
        Serial.printf("[UPLINK] Sent command key '%c' over LoRa.\r\n", cmd);
    }
}
