#include "core_switch_comms.h"

/**
 * @brief Handles incoming commands and sends the data through
 * to the appropriate function handlers.
 */
void ns_comms_handle_command(uint8_t report_id, uint16_t len, uint8_t* p_data)
{
    const char* TAG = "ns_comms_handle_command";

    /* Only 0x01 (rumble + sub-command) needs a reply. Everything else must
     * return before touching shared state. In particular, the console sends
     * 0x10 rumble-only reports continuously while a game vibrates. Handling
     * them used to clear the shared report buffer, advance the report timer,
     * and run the analog callback, which drained mouse motion that never
     * reached a 0x30 report. Rumble itself is not implemented. */
    if (report_id != COMM_RUMBLE_SUB)
    {
        if (report_id != COMM_RUMBLE_ONLY)
        {
            ESP_LOGI(TAG, "Unhandled output report: 0x%02X, len %u", report_id, len);
        }
        return;
    }

    // p_data[9] holds the sub-command ID.
    if (len < SUB_C_DATA_IDX || p_data == NULL)
    {
        ESP_LOGW(TAG, "Sub-command report too short: %u", len);
        return;
    }

    // Clear the report
    ns_report_clear();
    // Set report timer
    ns_report_settimer();
    // Set battery/connection byte
    ns_report_setbattconn();

    ns_input_long_s input = {0};

    hoja_analog_cb();
    hoja_button_remap_process();
    ns_input_translate_full(&input);
    // Set full report response buttons
    ns_report_setinputreport_full(&input);
    ns_input_report_size = 14;

    // Rumble and a sub-command.
    ESP_LOGI(TAG, "Sub-command with rumble data received.");

    // Set input report ID
    ns_report_setid(NS_REPORT_SUBCMD);

    // TODO parse rumble data

    // Pass off to the sub-command handler.
    ns_comms_handle_subcommand(p_data[9], len, p_data);

    // Send input report
    esp_bt_hid_device_send_report(ESP_HIDD_REPORT_TYPE_INTRDATA, 0x21, ns_input_report_size, ns_input_report);

}

// Handle 0x01 Output reports requiring sub-command response
void ns_comms_handle_subcommand(uint8_t command, uint16_t len, uint8_t* p_data)
{
    const char* TAG = "ns_comms_handle_subcommand";

    // Set defaults for all outgoing responses
    // to sub-commands.
    ns_report_setsubcmd(command);  
    ns_input_report_size = SUB_C_RESPONSE_LENGTH_DEFAULT;

    switch(command)
    {

        case SUBC_GET_CONTROLLERSTATE:
            ESP_LOGI(TAG, "SUBC - Get controller state.");
            ns_report_setack(0x80);
            
            break;

        case SUBC_GET_DEVINFO:
            ESP_LOGI(TAG, "SUBC - Get device info.");

            ns_report_setack(0x82);
            ns_report_sub_setdevinfo();
            break;

        case SUBC_SET_INPUTMODE:
            ESP_LOGI(TAG, "SUBC - Set input mode.");
            ns_report_setack(0x80);

            // Set the cycling input report mode.
            // This task gets pinned and sends repeatedly at a given frequency.
            ns_controller_setinputreportmode(p_data[SUB_C_DATA_IDX]);
            break;
        
        case SUBC_GET_TRIGGER_ET:
            ESP_LOGI(TAG, "SUBC - Get trigger elapsed time.");
            ns_report_setack(0x83);
            // 1000ms / 10 = value of 100.
            ns_report_sub_triggertime(100);
            break;

        case SUBC_SET_SHIPMODE:
            ESP_LOGI(TAG, "SUBC - Set ship mode.");
            ns_report_setack(0x80);
            ns_controller_setshipmode(p_data[SUB_C_DATA_IDX]);
            break;

        case SUBC_READ_SPI:
            ESP_LOGI(TAG, "SUBC - SPI read command: %X, %X. Len: %X / %d", p_data[11], p_data[10], p_data[14], p_data[14]);
            uint8_t tmp_addr = p_data[10] + p_data[14] - 1;
            ESP_LOGI(TAG, "Final address: %X", tmp_addr);
            ns_report_setack(0x90);

            ns_spi_readfromaddress(p_data[11], p_data[10], p_data[14]);
            break;

        case SUBC_ENABLE_IMU:
        {
            uint8_t mode = len > SUB_C_DATA_IDX ? p_data[SUB_C_DATA_IDX] : NS_IMU_MODE_OFF;
            ESP_LOGI(TAG, "SUBC - Enable IMU (Sixaxis): %d", mode);
            ns_report_setack(0x80);
            ns_imu_set_mode(mode);
            break;
        }

        case SUBC_SET_IMUSENSITIVITY:
            ESP_LOGI(TAG, "SUBC - Set IMU sensitivity.");
            ns_report_setack(0x80);
            if (len > SUB_C_DATA_IDX) {
                ns_imu_set_sensitivity(&p_data[SUB_C_DATA_IDX], len - SUB_C_DATA_IDX);
            }
            break;

        case SUBC_ENABLE_VIBRATION:
            ns_report_setack(0x80);

            //p_data[11] tells whether vib is on/off
            ESP_LOGI(TAG, "SUBC - Vibration Enable: %d", p_data[10]);

            // TO-DO - Enable vibration
            break;

        case SUBC_SET_PLAYER:
            ESP_LOGI(TAG, "SUBC - Set player number/lights: %X", p_data[SUB_C_DATA_IDX]);
            if (!loaded_settings.ns_controller_paired)
            {
                ns_savepairing(ns_hostAddress);
            }
            
            uint8_t player = p_data[SUB_C_DATA_IDX] & 0xF;

            switch(player)
            {
                default:
                case 1:
                    hoja_event_cb(HOJA_EVT_SYSTEM, HEVT_API_PLAYERNUM, 1);
                    break;

                case 3:
                    hoja_event_cb(HOJA_EVT_SYSTEM, HEVT_API_PLAYERNUM, 2);
                    break;

                case 7:
                    hoja_event_cb(HOJA_EVT_SYSTEM, HEVT_API_PLAYERNUM, 3);
                    break;

                case 15:
                    hoja_event_cb(HOJA_EVT_SYSTEM, HEVT_API_PLAYERNUM, 4);
                    break;
            }

            ns_report_setack(0x80);
            break;

        case SUBC_SET_MCUCONFIG:
            ESP_LOGI(TAG, "SUBC - Set MCU configuration.");
            ns_report_setack(0x80);
            break;

        case SUBC_SET_HCI_STATE:
            ESP_LOGI(TAG, "SUBC - Set HCI state.");

            // This sub-command shuts down the controller. Send our
            // callback accordingly!
            hoja_event_cb(HOJA_EVT_SYSTEM, HEVT_API_SHUTDOWN, 0x00);
            // Stop input loop
            core_ns_stop();
            break;
        
        default:
            ESP_LOGI(TAG, "SUBC - Unrecognized subcommand: %X", command);
            ns_report_setack(0x80);
            break;

    }
}
