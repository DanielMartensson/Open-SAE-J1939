#include <stdio.h>
#include <string.h>
#include "Open_SAE_J1939/Open_SAE_J1939.h"

/* A synchronous, in-memory link. No CAN interface or device is opened. */
typedef struct {
    uint32_t id;
    uint8_t data[8];
} Frame;

static Frame frames[16];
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

static void load_codes(struct DM1 *dm, uint8_t count) {
    uint8_t i;
    memset(dm, 0, sizeof(*dm));
    for (i = 0; i < count; i++) {
        dm->SPN[i] = 100U + i;
        dm->FMI[i] = 3;
        dm->occurrence_count[i] = 1;
    }
}

static int check_codes(const char *name, const struct DM1 *dm, uint8_t stored, uint8_t count) {
    uint8_t i;
    if (stored != count) {
        fprintf(stderr, "%s: %u trouble codes were sent, %u are stored\n", name, count, stored);
        return 1;
    }
    for (i = 0; i < count; i++) {
        if (dm->SPN[i] != 100U + i || dm->FMI[i] != 3) {
            fprintf(stderr, "%s: trouble code %u of %u is wrong\n", name, i + 1U, count);
            return 1;
        }
    }
    return 0;
}

int main(void) {
    /* Codes appear, are repaired one after the other, come back and are all repaired */
    const uint8_t counts[] = {3, 2, 1, 4, 1, 0, 2, 0};
    J1939 engine = {0};
    J1939 display = {0};
    unsigned int i;
    int failed = 0;

    engine.information_this_ECU.this_ECU_address = 0x00;
    display.information_this_ECU.this_ECU_address = 0x28;
    CAN_Set_Callback_Functions(send_frame, read_frame, NULL, delay_ms);

    for (i = 0; i < sizeof(counts); i++) {
        load_codes(&engine.this_dm.dm1, counts[i]);
        load_codes(&engine.this_dm.dm2, counts[i]);
        engine.this_dm.errors_dm1_active = counts[i];
        engine.this_dm.errors_dm2_active = counts[i];

        sent = received = 0;
        SAE_J1939_Response_Request_DM1(&engine, 0xFF);
        SAE_J1939_Response_Request_DM2(&engine, 0xFF);
        while (received < sent) {
            Open_SAE_J1939_Listen_For_Messages(&display);
        }

        failed |= check_codes("DM1", &display.from_other_ecu_dm.dm1, display.from_other_ecu_dm.errors_dm1_active, counts[i]);
        failed |= check_codes("DM2", &display.from_other_ecu_dm.dm2, display.from_other_ecu_dm.errors_dm2_active, counts[i]);
    }
    return failed;
}
