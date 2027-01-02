#include <stdio.h>
#include <string.h>
#include "Open_SAE_J1939/Open_SAE_J1939.h"

/* A synchronous, in-memory link. No CAN interface or device is opened. */
typedef struct {
    uint32_t id;
    uint8_t data[8];
} Frame;

static Frame frames[64];
static unsigned int sent;
static unsigned int received;

static void send_frame(uint32_t id, uint8_t dlc, uint8_t data[]) {
    frames[sent].id = id;
    memset(frames[sent].data, 0, 8);
    memcpy(frames[sent].data, data, dlc);
    sent++;
}

static void read_frame(uint32_t *id, uint8_t data[], bool *is_new) {
    *is_new = received < sent;
    if (*is_new) {
        *id = frames[received].id;
        memcpy(data, frames[received].data, 8);
        received++;
    }
}

static void delay_ms(uint8_t milliseconds) {
    (void)milliseconds;
}

/* Every length that fits MAX_IDENTIFICATION arrives complete, both as a single frame and over TP */
int main(void) {
    const uint8_t text[MAX_IDENTIFICATION + 1] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ1234";
    int failures = 0;
    uint8_t length;

    CAN_Set_Callback_Functions(send_frame, read_frame, NULL, delay_ms);

    for (length = 1; length <= MAX_IDENTIFICATION; length++) {
        J1939 requester = {0};
        J1939 responder = {0};
        struct Software_identification *mine = &responder.information_this_ECU.this_identifications.software_identification;
        struct Software_identification *theirs = &requester.from_other_ecu_identifications.software_identification;
        unsigned int i;

        sent = received = 0;
        requester.information_this_ECU.this_ECU_address = 0x90;
        responder.information_this_ECU.this_ECU_address = 0xA2;
        mine->number_of_fields = length;
        memcpy(mine->identifications, text, length);

        SAE_J1939_Send_Request_Software_Identification(&requester, 0xA2);
        for (i = 0; i < 32 && received < sent; i++) {
            Open_SAE_J1939_Listen_For_Messages(&responder);
            Open_SAE_J1939_Listen_For_Messages(&requester);
        }

        if (theirs->number_of_fields != length || memcmp(theirs->identifications, text, length) != 0) {
            fprintf(stderr, "length %u: got \"%.30s\"\n", length, (const char *)theirs->identifications);
            failures++;
        }
    }
    return failures != 0;
}
