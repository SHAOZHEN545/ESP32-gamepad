#include "core_switch_reports.h"
#include "core_switch_imu.h"

uint8_t ns_input_report_id = 0x00;
uint8_t ns_input_report[NS_INPUT_REPORT_BUFFERSIZE] = {};
uint16_t ns_input_report_size = 50;
uint16_t ns_report_timer;

/* The timer is advanced by the 0x30 report task and by sub-command replies
 * built in the Bluetooth callback task, so the increment must be atomic. */
static portMUX_TYPE s_report_timer_lock = portMUX_INITIALIZER_UNLOCKED;

static uint8_t ns_report_next_timer(void)
{
    uint8_t value;
    portENTER_CRITICAL(&s_report_timer_lock);
    value = (uint8_t) ns_report_timer;
    ns_report_timer = (ns_report_timer + 1) & 0xFF;
    portEXIT_CRITICAL(&s_report_timer_lock);
    return value;
}

static uint8_t ns_report_battconn_byte(void)
{
    return (uint8_t) ((ns_controller_data.battery_level_full << 4) | ns_controller_data.connection_info);
}

// Writes buttons and sticks (report bytes 2-11) into any report buffer.
static void ns_report_fill_input_full(uint8_t *report, ns_input_long_s *ns_input_long)
{
    report[2] = ns_input_long->right_buttons;
    report[3] = ns_input_long->shared_buttons;
    report[4] = ns_input_long->left_buttons;

    report[5] = (ns_input_long->ls_x & 0xFF);
    report[6] = (ns_input_long->ls_x & 0xF00) >> 8;
    report[7] = (ns_input_long->ls_y & 0xFF0) >> 4;
    report[8] = (ns_input_long->rs_x & 0xFF);
    report[9] = (ns_input_long->rs_x & 0xF00) >> 8;
    report[10] = (ns_input_long->rs_y & 0xFF0) >> 4;
    report[11] = 0x08;
}

// Clear the outgoing report data
void ns_report_clear(void)
{
    memset(ns_input_report, 0, sizeof(ns_input_report));
}

// Set the outgoing report ID (Byte 0).
void ns_report_setid(uint8_t report_id)
{
    ns_input_report_id = report_id;
}

// Set the outgoing report acknowledgement byte (Byte 13).
void ns_report_setack(uint8_t ack)
{
    ns_input_report[12] = ack;
}

// Set the outgoing report sub command parameter (Byte 14).
void ns_report_setsubcmd(uint8_t sub_cmd)
{
    ns_input_report[13] = sub_cmd;
}

// Set the outgoing report timer parameter and increment the timer (Byte 1).
void ns_report_settimer(void)
{
    ns_input_report[0] = ns_report_next_timer();
}

// Set the outgoing report to include battery/connection byte (Byte 2).
void ns_report_setbattconn(void)
{
    ns_input_report[1] = ns_report_battconn_byte();
}

// Sets the input report for full mode.
void ns_report_setinputreport_full(ns_input_long_s *ns_input_long)
{
    ns_report_fill_input_full(ns_input_report, ns_input_long);
}

// Sets the input report for short mode.
void ns_report_setinputreport_short(ns_input_short_s *ns_input_short)
{
    ns_input_report[0] = ns_input_short->buttons_first;
    ns_input_report[1] = ns_input_short->buttons_second;
    ns_input_report[2] = 0x8; //ns_input_short.stick_hat;

    // To-do: Sticks
    ns_input_report[3] = ns_input_short->l_stick[0];
    ns_input_report[4] = ns_input_short->l_stick[1];
    ns_input_report[5] = ns_input_short->l_stick[2];
    ns_input_report[6] = ns_input_short->l_stick[3];
    ns_input_report[7] = 0;
    ns_input_report[8] = 0;
    ns_input_report[9] = 0;
    ns_input_report[10] = 0;
}

//This sets a portion of the input report in bulk. Cleaner input report setting
void ns_report_bulkset(uint8_t start_idx, uint8_t* data, uint8_t len)
{
    memcpy(&ns_input_report[start_idx], data, len);
}

// Set the input report data for the 'Get Device Info' subcommand 0x02.
void ns_report_sub_setdevinfo(void)
{
    ns_input_report[14] = NS_FW_PRIMARY;
    ns_input_report[15] = NS_FW_SECONDARY;

    ns_input_report[16] = ns_controller_data.controller_type_primary;
    ns_input_report[17] = ns_controller_data.controller_type_secondary;
    
    ns_report_bulkset(18, loaded_settings.ns_client_bt_address, 6); // Send client bt address Big Endian
    ns_input_report[24] = 0x00; //0x1C; // Default 0x01
    ns_input_report[25] = 0x02; //NS_COLOR_SET; 

    ns_input_report_size += 12;
}

/**
 * @brief Set the input report data for the 'Triggers elapsed time' subcommand 0x04.
 * This will set the same elapsed time for all relevant buttons since this only seems
 * to be used in connection mode where the L/R buttons need to be pressed to connect.
 * 
 * Some technical notes for you nerds out there-- This is used to help set up which player number a controller is.
 * A controller on Nintendo switch is 'connected' but then nothing happens until the console knows when the L/R
 * (Or ZL/ZR or SL/SR) buttons have been pressed last. It seems a bit convoluted to me but whatever!
 * 
 * @param[in] time_10_ms Time of milisecconds divided by 10. Example: 1000ms/10 = 100. 
 */
void ns_report_sub_triggertime(uint16_t time_10_ms)
{
    uint8_t upper_ms = 0xFF & time_10_ms;
    uint8_t lower_ms = (0xFF00 & time_10_ms) >> 8;

    // Set all button groups
    // L - 15, 16
    // R - 17, 18
    // ZL - 19, 20
    // ZR - 21, 22
    // SL - 23, 24
    // SR - 25, 26
    // Home - 27, 28

    for(uint8_t i = 0; i < 14; i+=2)
    {
        ns_input_report[14 + i] = upper_ms;
        ns_input_report[15 + i] = lower_ms;
    }

    ns_input_report_size += 14;
}

// Handle sub command report for set ship mode
void ns_report_sub_setshipmode(uint8_t ship_mode)
{
    if (ship_mode != 0x00 || ship_mode != 0x01) return;

    // Handle adjusting ship mode.
    hoja_event_cb(HOJA_EVT_SYSTEM, HEVT_API_SHUTDOWN, 0x00);
}

// Length of HID report for short inputs.
#define NS_REPORT_SHORT_LEN 12

// Task used to send short or simple inputs.
// Only sends input when data is changed! SOOPER.
void ns_report_task_sendshort(void * parameters)
{
    const char* TAG = "ns_report_task_sendshort";
    ESP_LOGI(TAG, "Sending short (0x3F) reports on core %d\n", xPortGetCoreID());
    ns_input_short_s ns_input_short = {0};
    ns_input_short_s ns_input_short_last = {0};

    for(;;)
    {
        ns_report_clear();

        // TODO remove and replace with defines for all report IDs.
        // ns_report_setid(NS_REPORT_SHORT);

        ns_input_report_size = 12;
        // Update buttons and analog
        ns_input_translate_short(&ns_input_short);
        ns_report_setinputreport_short(&ns_input_short);

        esp_bt_hid_device_send_report(ESP_HIDD_REPORT_TYPE_INTRDATA, NS_REPORT_SHORT, NS_REPORT_SHORT_LEN, ns_input_report);
        
        vTaskDelay(16 / portTICK_PERIOD_MS); 
    }
}

// Length of HID report for standard or full inputs.
#define NS_REPORT_STANDARD_LEN  (NS_IMU_STANDARD_REPORT_OFFSET + NS_IMU_STANDARD_REPORT_SIZE)

// Task used to send standard or "full" inputs.
// Only sends input when there is a change to the 
// data! Very nice.
void ns_report_task_sendstandard(void * parameters)
{
    const char* TAG = "ns_report_task_sendstandard";
    ESP_LOGI(TAG, "Sending standard (0x30) reports on core %d\n", xPortGetCoreID());

    ns_input_long_s ns_input_long   = {0};
    ns_input_long_s ns_input_long_last   = {0};

    /* This task builds its reports in its own buffer. The shared
     * ns_input_report buffer belongs to sub-command replies, which the
     * Bluetooth callback task builds and which can preempt this task. */
    uint8_t report[NS_REPORT_STANDARD_LEN];

    const TickType_t period = (pdMS_TO_TICKS(10) > 0) ? pdMS_TO_TICKS(10) : 1;
    TickType_t last_wake = xTaskGetTickCount();

    for(;;)
    {
        // Check the sticks once
        hoja_analog_cb();
        hoja_button_remap_process();
        ns_input_translate_full(&ns_input_long);

        // Sixaxis reports are time-based, so continue sending at the input
        // cadence while the Switch has enabled IMU input.
        if (ns_input_compare_full(&ns_input_long, &ns_input_long_last) || ns_imu_is_enabled())
        {
            memset(report, 0, sizeof(report));
            report[0] = ns_report_next_timer();
            report[1] = ns_report_battconn_byte();
            ns_report_fill_input_full(report, &ns_input_long);
            ns_imu_pack_standard_report(report);

            esp_bt_hid_device_send_report(ESP_HIDD_REPORT_TYPE_INTRDATA, NS_REPORT_FULL, NS_REPORT_STANDARD_LEN, report);

            // Copy data into "last" buffer for future comparison
            memcpy(&ns_input_long_last, &ns_input_long, sizeof(ns_input_long_s));
        }

        // Reset HOJA buttons
        // The reset function called below should be commented out. Otherwise the button status will constantly and wrongly flip while long-pressing buttons
        // hoja_button_reset();

        // Keep a steady cadence even when the Bluetooth task preempts us.
        vTaskDelayUntil(&last_wake, period);
    }
}

// Send a stream of empty reports
// Intended to get the Nintendo Switch console
// to respond to us because the controller gets lonely when
// it pairs initially :(
void ns_report_task_sendempty(void * parameters)
{
    const char* TAG = "ns_report_task_sendempty";
    ESP_LOGI(TAG, "Sending empty reports on core %d\n", xPortGetCoreID());
    uint8_t tmp[2] = {ns_input_report[0], 0x00};

    for(;;)
    {   
        // Set report timer
        ns_report_settimer();
        esp_bt_hid_device_send_report(ESP_HIDD_REPORT_TYPE_INTRDATA, 0xA1, 2, tmp);
        vTaskDelay(8 / portTICK_PERIOD_MS);
    }
}
