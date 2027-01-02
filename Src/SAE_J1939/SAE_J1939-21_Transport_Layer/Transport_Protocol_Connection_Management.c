/*
 * Transport_Protocol_Connection_Management.c
 *
 *  Created on: 14 juli 2021
 *      Author: Daniel Mårtensson
 */

#include "Transport_Layer.h"
#include "SAE_J1939/SAE_J1939_Enums/Enum_Abort_Sender.h"

/*
 * Store information about sequence data packages from other ECU who are going to send to this ECU
 * PGN: 0x00EC00 (60416)
 */
void SAE_J1939_Read_Transport_Protocol_Connection_Management(J1939 *j1939, uint8_t SA, uint8_t data[]) {
	/* Read the control byte */
	j1939->from_other_ecu_tp_cm.control_byte = data[0];

	/* PGN */
	j1939->from_other_ecu_tp_cm.PGN_of_the_packeted_message = (data[7] << 16) | (data[6] << 8) | data[5];

	/* Source address */
	j1939->from_other_ecu_tp_cm.from_ecu_address = SA;

	/* A connection management BAM/RTS must announce a message that fits the
	 * receive buffer used by TP_DT (J1939-21 caps this at 1785 bytes). */
	if ((data[0] == CONTROL_BYTE_TP_CM_RTS || data[0] == CONTROL_BYTE_TP_CM_BAM) &&
			(((data[2] << 8) | data[1]) > MAX_TP_DT || data[3] == 0)) {
		j1939->from_other_ecu_tp_cm.control_byte = 0;
		return;
	}

	/* Check the control byte */
	switch (data[0]) {
		case CONTROL_BYTE_TP_CM_RTS:
			/* Set the RTS values */
			j1939->from_other_ecu_tp_cm.total_message_size_being_transmitted = (data[2] << 8) | data[1];
			j1939->from_other_ecu_tp_cm.number_of_packages_being_transmitted = data[3];

			/* New connection - Forget the SNs from a BAM or from a connection that never got its EndOfMsgACK */
			memset(j1939->this_ecu_tp_cm.previous_sequence_numbers, 0, sizeof(j1939->this_ecu_tp_cm.previous_sequence_numbers));

			/* Send CTS */
			j1939->this_ecu_tp_cm.control_byte = CONTROL_BYTE_TP_CM_CTS;
			j1939->this_ecu_tp_cm.number_of_packets_to_be_transmitted = 1;
			j1939->this_ecu_tp_cm.next_packet_number_transmitted = 1;
			j1939->this_ecu_tp_cm.PGN_of_the_packeted_message = (data[7] << 16) | (data[6] << 8) | data[5];
			SAE_J1939_Send_Transport_Protocol_Connection_Management(j1939, SA);
			break;
		case CONTROL_BYTE_TP_CM_CTS:
			j1939->from_other_ecu_tp_cm.number_of_packets_to_be_transmitted = data[1];
			j1939->from_other_ecu_tp_cm.next_packet_number_transmitted = data[2];
			SAE_J1939_Send_Transport_Protocol_Data_Transfer(j1939, SA);
			break;
		case CONTROL_BYTE_TP_CM_BAM:
			j1939->from_other_ecu_tp_cm.total_message_size_being_transmitted = (data[2] << 8) | data[1];
			j1939->from_other_ecu_tp_cm.number_of_packages_being_transmitted = data[3];
			j1939->this_ecu_tp_cm.next_packet_number_transmitted = 1; /* First BAM packet expected */
			SAE_J1939_Send_Transport_Protocol_Data_Transfer(j1939, SA);
			break;
		case CONTROL_BYTE_TP_CM_EndOfMsgACK:
			j1939->from_other_ecu_tp_cm.total_number_of_bytes_received = (data[2] << 8) | data[1];
			j1939->from_other_ecu_tp_cm.total_number_of_packages_received = data[3];
			/* End of transmission, reset the SN array */
			for (int i = 0; i < 256; i++) {
				j1939->this_ecu_tp_cm.previous_sequence_numbers[i] = false;
			}
			break;
		case CONTROL_BYTE_TP_CM_ABORT:
			j1939->from_other_ecu_tp_cm.connecting_abort_reason = data[1];
			j1939->from_other_ecu_tp_cm.connecting_abort_sender = data[2];
	}
}

/*
 * Send information to other ECU about how much sequence data packages this ECU is going to send to other ECU
 * PGN: 0x00EC00 (60416)
 */
ENUM_J1939_STATUS_CODES SAE_J1939_Send_Transport_Protocol_Connection_Management(J1939 *j1939, uint8_t DA) {
	uint32_t ID = (0x1CEC << 16) | (DA << 8) | j1939->information_this_ECU.this_ECU_address;
	uint8_t data[8] = { 0 };

	/* Read the control byte */
	data[0] = j1939->this_ecu_tp_cm.control_byte;

	/* Check the control byte */
	switch (data[0]) {
		case CONTROL_BYTE_TP_CM_RTS:
			data[1] = j1939->this_ecu_tp_cm.total_message_size_being_transmitted;
			data[2] = j1939->this_ecu_tp_cm.total_message_size_being_transmitted >> 8;
			data[3] = j1939->this_ecu_tp_cm.number_of_packages_being_transmitted;
			data[4] = 0x01; 															/* Max number of packages to be transmitted at once */
			break;
		case CONTROL_BYTE_TP_CM_CTS:
			data[1] = j1939->this_ecu_tp_cm.number_of_packets_to_be_transmitted;
			data[2] = j1939->this_ecu_tp_cm.next_packet_number_transmitted;
			data[3] = 0xFF; 															/* Reserved */
			data[4] = 0xFF; 															/* Reserved */
			break;
		case CONTROL_BYTE_TP_CM_BAM:
			data[1] = j1939->this_ecu_tp_cm.total_message_size_being_transmitted;
			data[2] = j1939->this_ecu_tp_cm.total_message_size_being_transmitted >> 8;
			data[3] = j1939->this_ecu_tp_cm.number_of_packages_being_transmitted;
			data[4] = 0xFF; 															/* Reserved */
			break;
		case CONTROL_BYTE_TP_CM_EndOfMsgACK:
			/* End of transmission, reset the SN array */
			for (int i = 0; i < 256; i++) {
				j1939->this_ecu_tp_cm.previous_sequence_numbers[i] = false;
			}
			data[1] = j1939->this_ecu_tp_cm.total_number_of_bytes_received;
			data[2] = j1939->this_ecu_tp_cm.total_number_of_bytes_received >> 8;
			data[3] = j1939->this_ecu_tp_cm.total_number_of_packages_received;
			data[4] = 0xFF; 															/* Reserved */
			break;
		case CONTROL_BYTE_TP_CM_ABORT:
			data[1] = j1939->this_ecu_tp_cm.connecting_abort_reason;
			/*
				J1939-21 specifies that Byte 3 is divided as such:
					Bits 1-2: 	00b = abort sent from the Controller Application that sent the RTS (Originator)
								01b = abort sent from the Controller Application that sent the CTS (Responder)
								10b = Reserved by SAE
								11b = Not specified/Not supported
					Bits 3-8: Reserved, must be set to 1.
				This produces:	11111100b = 0xFC for aborts generated by an originator
								11111101b = 0xFD for aborts generated by a responder
			*/
			if (j1939->this_ecu_tp_cm.connecting_abort_sender != RESPONDER) {
				data[2] = 0xFC; /* Originator causes the abort */
			} else {
				data[2] = 0xFD; /* Responder causes the abort */
			}
			data[3] = 0xFF;																/* Reserved */
			data[4] = 0xFF;																/* Reserved */
			break;
	}
	
	/* PGN */
	data[5] = j1939->this_ecu_tp_cm.PGN_of_the_packeted_message;
	data[6] = j1939->this_ecu_tp_cm.PGN_of_the_packeted_message >> 8;
	data[7] = j1939->this_ecu_tp_cm.PGN_of_the_packeted_message >> 16;

	return CAN_Send_Message(ID, data);
}
