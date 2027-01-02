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

/* Request the component identification and check that the addressed (RTS/CTS) transfer completes */
static int transfer(J1939 *requester, J1939 *responder, const char *after) {
    struct Component_identification *theirs = &requester->from_other_ecu_identifications.component_identification;
    unsigned int i;

    memset(theirs, 0, sizeof(*theirs));
    SAE_J1939_Send_Request_Component_Identification(requester, 0xA2);
    for (i = 0; i < 16 && received < sent; i++) {
        Open_SAE_J1939_Listen_For_Messages(responder);
        Open_SAE_J1939_Listen_For_Messages(requester);
    }
    if (memcmp(theirs->component_model_name, "MODEL", 5) != 0) {
        fprintf(stderr, "RTS/CTS transfer after %s failed, abort reason %u\n", after, requester->this_ecu_tp_cm.connecting_abort_reason);
        return 1;
    }
    return 0;
}

int main(void) {
    J1939 requester = {0};
    J1939 responder = {0};
    struct Component_identification *mine = &responder.information_this_ECU.this_identifications.component_identification;
    int failures = 0;

    requester.information_this_ECU.this_ECU_address = 0x90;
    responder.information_this_ECU.this_ECU_address = 0xA2;
    mine->length_of_each_field = 5;
    memcpy(mine->component_model_name, "MODEL", 5);
    CAN_Set_Callback_Functions(send_frame, read_frame, NULL, delay_ms);

    /* Broadcast two DM1 codes as a BAM */
    responder.this_dm.errors_dm1_active = 2;
    responder.this_dm.dm1.SPN[0] = 100;
    responder.this_dm.dm1.SPN[1] = 200;
    SAE_J1939_Response_Request_DM1(&responder, 0xFF);
    while (received < sent) {
        Open_SAE_J1939_Listen_For_Messages(&requester);
    }
    if (requester.from_other_ecu_dm.dm1.SPN[1] != 200) {
        fprintf(stderr, "DM1 was not received\n");
        return 1;
    }
    failures += transfer(&requester, &responder, "a BAM");

    /* Lose the connection after the first packet: request -> RTS -> CTS -> DT */
    SAE_J1939_Send_Request_Component_Identification(&requester, 0xA2);
    Open_SAE_J1939_Listen_For_Messages(&responder);
    Open_SAE_J1939_Listen_For_Messages(&requester);
    Open_SAE_J1939_Listen_For_Messages(&responder);
    Open_SAE_J1939_Listen_For_Messages(&requester);
    received = sent;
    failures += transfer(&requester, &responder, "a lost connection");

    return failures != 0;
}
