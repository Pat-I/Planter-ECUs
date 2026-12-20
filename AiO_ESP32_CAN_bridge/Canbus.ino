// inspired by BabtaiRTK @ 2025
//Stitched together by Pat @ 2026 (Updated for ISOBUS 29-bit compliance @ 2026)
// For the ESP32
// Sends and receives AOG PGNs over ISOBUS (ISO 11783 / SAE J1939 @ 250 kbps).

// CanDecode();      add to main loop; then read completed frames from CANreceiveBuffer[]
// EncodeAOGtoCAN(); call to send AOG PGN frames over ISOBUS
// Caninit();        add to main setup() after doSetup()

// ISOBUS 29-bit CAN ID Format (Proprietary B):
// Priority: 6 (0x18) | PGN: 0xFFAA | Source Address: dynamic (0x80 to 0xF7 via Address Claim)
// Example CAN ID: 0x18FFAA80

// Payload Format (all 8-byte CAN frames use the same unified structure):
// byte 0:   Message Sequence Number (0..255, identical for all packets of a single AOG PGN, +1 per PGN)
// byte 1:   [Bits 7..6: 2 reserved flag bits] | [Bits 5..0: 6-bit packetIndex (1..63)]
// byte 2..7: Up to 6 bytes of AOG data stream: [AOG_Src, AOG_PGN, PayloadLen, Data..., AOG_CRC]
//            Total expected packets = (PayloadLen + 9) / 6

//#include <ESP32-TWAI-CAN.hpp>
#include "esp_mac.h"  // Required to read the ESP32 unique hardware MAC address

// Global variables storing this module's active ISOBUS address (0x80 to 0xF7) and 64-bit NAME
uint8_t myIsobusAddr = 0x80;
uint8_t myIsobusName[8];

// Builds a unique 64-bit ISOBUS NAME using the ESP32 hardware MAC address
void buildIsobusName() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);

  // 21-bit Identity Number derived from the unique MAC address
  uint32_t identityNumber = ((uint32_t)(mac[3] & 0x1F) * 65536UL) | ((uint32_t)mac[4] * 256UL) | mac[5];

  // Standard ISOBUS NAME fields (declared here)
  uint16_t manufacturerCode = 0x7FF;  // 2047 = Generic / DIY manufacturer
  uint8_t ecuInstance = 0;
  uint8_t functionInstance = 0;
  uint8_t functionCode = 130;  // 130 = Auxiliary / Secondary controller
  uint8_t deviceClass = 0;     // 0 = Non-specific system
  uint8_t deviceClassInst = 0;
  uint8_t industryGroup = 2;         // 2 = Agricultural and Forestry equipment
  uint8_t arbitraryAddrCapable = 1;  // 1 = Capable of dynamic address claiming

  // Assemble the 8-byte NAME (Little Endian per ISO 11783-5)
  myIsobusName[0] = identityNumber & 0xFF;
  myIsobusName[1] = (identityNumber / 256UL) & 0xFF;
  myIsobusName[2] = ((identityNumber / 65536UL) & 0x1F) | ((manufacturerCode & 0x07) * 32);
  myIsobusName[3] = (manufacturerCode / 8) & 0xFF;
  myIsobusName[4] = (functionInstance * 8) | (ecuInstance & 0x07);
  myIsobusName[5] = functionCode;
  myIsobusName[6] = (deviceClass * 2);
  myIsobusName[7] = (arbitraryAddrCapable * 128) | ((industryGroup & 0x07) * 16) | (deviceClassInst & 0x0F);
}

// Broadcasts an Address Claimed message (PGN 0xEE00) for the given source address
void sendAddressClaim(uint8_t addr) {
  twai_message_t tx_msg = {};
  // Priority 6 (0x18), PGN 0xEE00 (PDU1 to Global Dest 0xFF), Source = addr
  tx_msg.identifier = 0x18EEFF00 | addr;
  tx_msg.extd = 1;
  tx_msg.data_length_code = 8;
  memcpy(tx_msg.data, myIsobusName, 8);
  twai_transmit(&tx_msg, pdMS_TO_TICKS(50));
}

// Compares local 64-bit NAME with another ECU's NAME
// Returns: -1 if local NAME is smaller (wins), +1 if other NAME is smaller (loses), 0 if identical
int compareIsobusNames(const uint8_t* otherName) {
  for (int i = 7; i >= 0; i--) {
    if (myIsobusName[i] < otherName[i]) return -1;
    if (myIsobusName[i] > otherName[i]) return 1;
  }
  return 0;
}

#define CAN_TX 3  // XIAO D6
#define CAN_RX 4  // XIAO D7

//CanFrame SendCan8;
twai_message_t RCV;

// Startup address negotiation procedure (call inside Caninit() after twai_start())
uint8_t claimIsobusAddress(uint8_t preferredAddr = 0x80) {
  buildIsobusName();
  uint8_t candidateAddr = preferredAddr;

  while (candidateAddr <= 0xF7) {  // Official dynamic range: 128 (0x80) to 247 (0xF7)
    sendAddressClaim(candidateAddr);

    // Listen to the bus for 250 ms to detect any address conflict
    uint32_t startWait = millis();
    bool conflict = false;

    while (millis() - startWait < 250) {
      twai_message_t rx_msg;
      if (twai_receive(&rx_msg, pdMS_TO_TICKS(10)) == ESP_OK) {
        // Check if another ECU claims the exact same address (PGN 0xEE00)
        if (rx_msg.extd && ((rx_msg.identifier & 0x00FFFF00) == 0x00EE0000)) {
          uint8_t otherAddr = rx_msg.identifier & 0xFF;
          if (otherAddr == candidateAddr && rx_msg.data_length_code == 8) {
            if (compareIsobusNames(rx_msg.data) < 0) {
              // Local NAME is smaller: we win, re-assert our address
              sendAddressClaim(candidateAddr);
            } else {
              // Other NAME is smaller: we lose, try the next address
              conflict = true;
              break;
            }
          }
        }
      }
    }

    if (!conflict) {
      Serial.printf("ISOBUS Address Claimed: 0x%02X\n", candidateAddr);
      return candidateAddr;  // Address successfully secured
    }

    candidateAddr++;  // Try 0x81, 0x82, etc.
  }

  Serial.println("ERROR: No free ISOBUS address available!");
  return 0xFE;  // 254 = Null Address (Cannot Claim Address per ISO 11783-5)
}

// Runtime address management (call inside CanDecode() for every received extended frame)
void handleIsobusAddressManagement(const twai_message_t& rx_msg) {
  if (!rx_msg.extd) return;

  uint32_t pgn = (rx_msg.identifier >> 8) & 0xFFFF;

  // 1. Respond to Request for Address Claimed (PGN 0xEA00) from tractor/UT or other modules
  if ((pgn & 0xFF00) == 0xEA00) {
    uint8_t destAddr = rx_msg.identifier & 0xFF;  // Note: in PDU1, DA is bits 15..8, SA is bits 7..0
    uint8_t pduDest = (rx_msg.identifier >> 8) & 0xFF;
    if (pduDest == 0xFF || pduDest == myIsobusAddr) {
      if (rx_msg.data_length_code >= 3 && rx_msg.data[0] == 0x00 && rx_msg.data[1] == 0xEE && rx_msg.data[2] == 0x00) {
        sendAddressClaim(myIsobusAddr);
      }
    }
  }

  // 2. Defend or yield our active address if another module boots up and claims the same address
  if ((pgn & 0xFF00) == 0xEE00) {
    uint8_t otherAddr = rx_msg.identifier & 0xFF;
    if (otherAddr == myIsobusAddr && rx_msg.data_length_code == 8) {
      if (compareIsobusNames(rx_msg.data) < 0) {
        // We have priority: immediately re-broadcast our Address Claim to defend our address
        sendAddressClaim(myIsobusAddr);
      } else {
        // The newcomer has priority: yield our address and claim a new free one
        Serial.printf("ISOBUS Address 0x%02X lost to higher priority ECU, re-claiming...\n", myIsobusAddr);
        uint8_t nextAddr = (myIsobusAddr < 0xF7) ? (myIsobusAddr + 1) : 0x80;
        myIsobusAddr = claimIsobusAddress(nextAddr);
      }
    }
  }
}

void Caninit() {
  // TWAI_MODE_NO_ACK allows the message to send without an external node acknowledging it.
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX, TWAI_MODE_NO_ACK);

  g_config.tx_queue_len = 64;  // High buffer for AgOpenGPS bursts
  g_config.rx_queue_len = 64;  // High buffer for receiving bursts

  // 2. Timing Config: Set to 250kbps to match your Teensy
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_250KBITS();

  // 3. Filter Config: Accept all incoming messages
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  // Install and Start the driver
  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    Serial.println("TWAI Driver Installed");
  } else {
    Serial.println("Failed to install TWAI driver");
    return;
  }

  if (twai_start() == ESP_OK) {
    Serial.println("TWAI Driver Started in NO-ACK Mode");
  } else {
    Serial.println("Failed to start TWAI driver");
    return;
  }

  myIsobusAddr = claimIsobusAddress(0x80);
}

void CanDecode() {
    // Run timeout cleanup only every 16 ms (2 * 8ms ticks)
  static uint8_t lastCheck8ms = 0;
  uint8_t now8ms = (uint8_t)(millis() >> 3);
  if ((uint8_t)(now8ms - lastCheck8ms) >= 2) {
    lastCheck8ms = now8ms;
    CanCheckOldArray(now8ms);
  }

  while (twai_receive(&RCV, pdMS_TO_TICKS(0)) == ESP_OK) {  //received a sentence

    handleIsobusAddressManagement(RCV);  

    // Filter for our proprietary PGN 0xFFAA (29-bit extended frame)
    if (RCV.extd && (((RCV.identifier >> 8) & 0xFFFF) == 0xFFAA)) {     
      uint8_t senderAddr = RCV.identifier & 0xFF;
      uint8_t msgSeq = RCV.data[0];
      uint8_t flags = (RCV.data[1] >> 6) & 0x03;  // 2 reserved bits
      uint8_t packetIndex = RCV.data[1] & 0x3F;   // 6-bit packet index

      //check for an empty byte array
      uint8_t arrayNbr = CANreceiveBufferNbr;
      for (uint8_t j = 0; j < CANreceiveBufferNbr; j++) {
        if (CANreceiveBuffer[j][0] == 0) {
          arrayNbr = j;
          break;
        }
      }
      if (arrayNbr < CANreceiveBufferNbr) {  //we have an empty array

        if (packetIndex == 1)  // new message
        {
          //format of CANreceiveBuffer[arrayNbr]:
          // code, loopCounter, CANsource, sequence, Source, Dest, lenght, Data......., CRC (only if data > 8)
          CANreceiveBuffer[arrayNbr][0] = 2;  //this mean we are writing a longer PGN, it will increase at each append
          CANreceiveBuffer[arrayNbr][1] = now8ms; // Timestamp in 8ms ticks
          CANreceiveBuffer[arrayNbr][2] = senderAddr;
          CANreceiveBuffer[arrayNbr][3] = msgSeq;  //sequence nbr
          memcpy(&CANreceiveBuffer[arrayNbr][4], &RCV.data[2], 6);
          //Source, Dest, lenght, Data, Data, Data,

          //Lenght is Data lenght

          if (CANreceiveBuffer[arrayNbr][6] <= 2) CANreceiveBuffer[arrayNbr][0] = 1;  // message is complete
        }
      }//else Serial.println("No free array");
      if (packetIndex >= 2) {
        for (uint8_t k = 0; k < CANreceiveBufferNbr; k++) {
          if (packetIndex == CANreceiveBuffer[k][0] && senderAddr == CANreceiveBuffer[k][2] && msgSeq == CANreceiveBuffer[k][3]) {
            //It's the next message
            uint8_t messageTotal = ((CANreceiveBuffer[k][6] + 9) / 6);
            if (packetIndex < messageTotal) {
              CANreceiveBuffer[k][0] = packetIndex + 1;
            } else {
              CANreceiveBuffer[k][0] = 1;  //last part, ready to read
            }
            CANreceiveBuffer[k][1] = now8ms; // Timestamp in 8ms ticks

            memcpy(&CANreceiveBuffer[k][packetIndex * 6 - 2], &RCV.data[2], 6);
            break;
          }
        }
      }
    }
  }
}

void CanCheckOldArray(uint8_t now8ms) {
  // Check off old incomplete arrays; destroy after ~200 ms (25 * 8ms ticks) without a new packet
  for (uint8_t k = 0; k < CANreceiveBufferNbr; k++) {
    if (CANreceiveBuffer[k][0] >= 2) {
      if ((uint8_t)(now8ms - CANreceiveBuffer[k][1]) > 25) {
        CANreceiveBuffer[k][0] = 0;  // array erased
      }
    }
  }
}

void EncodeAOGtoCAN(const uint8_t* data, uint8_t dataLen) {
  // Do not transmit proprietary messages if we don't hold a valid ISOBUS address
  if (myIsobusAddr >= 0xFE) return;

  // Incoming 'data' format: [0]=0x80, [1]=0x81, [2]=src, [3]=pgn, [4]=payloadLen, [5..]=payload, [5+payloadLen]=crc
  if (dataLen >= 6 && data[2] > 0 && data[3] > 0) {
    uint8_t payloadLen = data[4];
    // Total AOG bytes to transmit over CAN: src(1) + pgn(1) + len(1) + payload(payloadLen) + crc(1)
    uint8_t totalBytes = payloadLen + 4;
    uint8_t numMsgs    = (totalBytes + 5) / 6; // Total CAN frames needed (max 44)

    if (numMsgs > 63 || (uint16_t)(payloadLen + 6) > dataLen) return; // Safety check

    AOGtoCANseq++; // Increment message sequence number (0..255)

    twai_message_t tx_msg = {};
    tx_msg.identifier       = 0x18FFAA00 | myIsobusAddr;
    tx_msg.extd             = 1;
    tx_msg.rtr              = 0;
    tx_msg.data_length_code = 8;

    const uint8_t* srcPtr = &data[2]; // Starts at 'src', followed by 'pgn', 'len', 'data...', 'crc'
    uint8_t remaining = totalBytes;

    for (uint8_t i = 0; i < numMsgs; i++) {
      uint8_t packetIndex = i + 1; // Starts at 1 (1..63)
      uint8_t flags = 0;           // 2 reserved bits (0..3)

      tx_msg.data[0] = AOGtoCANseq;
      tx_msg.data[1] = ((flags & 0x03) << 6) | (packetIndex & 0x3F);

      // Copy up to 6 bytes of AOG payload, pad remaining bytes with 0 on the last packet
      uint8_t chunk = (remaining >= 6) ? 6 : remaining;
      memset(&tx_msg.data[2], 0, 6);
      memcpy(&tx_msg.data[2], srcPtr, chunk);

      // Transmit with a very short 1ms timeout so loop() never stalls
      twai_transmit(&tx_msg, pdMS_TO_TICKS(1));

      srcPtr    += chunk;
      remaining -= chunk;
    }
  }
}