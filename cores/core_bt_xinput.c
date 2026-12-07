#include "core_bt_xinput.h"
#include "esp_gatt_common_api.h"

TaskHandle_t xinput_bt_task_handle = NULL;

static const char *XI_TAG = "core_bt_xinput";

// Send loop period. At the default 100 Hz FreeRTOS tick this rounds up to
// one tick (10 ms).
#define XINPUT_SEND_PERIOD_MS 8
// Resend the current state at least this often while connected.
#define XINPUT_REFRESH_MS 100
// Most input reports allowed to wait in the BLE controller at once.
//
// A notification that the stack accepts waits in the controller until the
// host acknowledges it. Sending faster than the host polls the link (for
// example, a stick that changes every 10 ms on a 15 ms connection interval)
// fills those buffers, then the L2CAP queue, and each new report waits behind
// older ones: the stick reacts late and then keeps moving after release.
// When the queue is full, esp_ble_gatts_send_indicate() fails with ESP_FAIL
// ("Send Input Indicate Failed: -1"). Holding new reports back while the
// queue is long keeps the reports the host receives recent.
//
// The limit must still cover the gap between host acknowledgements. In the
// 2026-12-05 test with a limit of 2, most due reports were held back and only
// about 10 to 20 per second got out while a stick moved. The host then saw
// each new position late, even with no errors.
#define XINPUT_MAX_IN_FLIGHT 5
// Send times remembered for the send-to-acknowledge statistic. Must be at
// least XINPUT_MAX_IN_FLIGHT.
#define XINPUT_ACK_TRACK_MAX 8
// Send task stack. ESP-IDF logging from inside esp_hidd_dev_input_set() needs
// more than the previous 2048 bytes.
#define XINPUT_TASK_STACK_SIZE 4096
// Log link statistics this often while connected.
#define XINPUT_STATS_MS 10000

/*
 * Notification subscription restore.
 *
 * ESP-IDF 5.0.1's BLE HID device only sends an input report after the host
 * writes that report's Client Characteristic Configuration descriptor (CCCD).
 * It keeps that value only in RAM, so it is 0 after every power-up. A bonded
 * host may assume the subscription persisted (BLE allows that) and never
 * rewrite it. The PC then shows the controller as connected but receives no
 * input until the pairing is removed and redone. To avoid that, the input
 * report CCCD is re-enabled once a link is encrypted, unless the host has
 * already written it on this connection.
 */
static esp_gatt_if_t s_hid_gatts_if = ESP_GATT_IF_NONE;
static uint16_t s_input_ccc_handle = 0;
static uint16_t s_conn_id = 0;
static bool s_input_ccc_written = false;

// Finds the input report's CCCD in the HID service attribute table. The
// Report Reference descriptor holds {report ID, report type}; for an input
// report, the CCCD is the attribute just before it.
static void xinput_find_input_ccc(esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
    if (param->add_attr_tab.status != ESP_GATT_OK ||
        param->add_attr_tab.svc_uuid.len != ESP_UUID_LEN_16 ||
        param->add_attr_tab.svc_uuid.uuid.uuid16 != ESP_GATT_UUID_HID_SVC)
    {
        return;
    }

    for (uint16_t i = 1; i < param->add_attr_tab.num_handle; i++)
    {
        uint16_t length = 0;
        const uint8_t *value = NULL;
        if (esp_ble_gatts_get_attr_value(param->add_attr_tab.handles[i], &length, &value) != ESP_GATT_OK)
        {
            continue;
        }
        if (length == 2 && value != NULL &&
            value[0] == XI_INPUT_REPORT_ID && value[1] == ESP_HID_REPORT_TYPE_INPUT)
        {
            s_hid_gatts_if = gatts_if;
            s_input_ccc_handle = param->add_attr_tab.handles[i - 1];
            ESP_LOGI(XI_TAG, "Input report CCCD handle: 0x%04x", s_input_ccc_handle);
            return;
        }
    }
    ESP_LOGW(XI_TAG, "Input report CCCD not found; notifications will not be restored.");
}

// GATTS callback: forwards everything to the ESP-IDF HID device handler and
// tracks what the subscription restore needs.
static void xinput_gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
    esp_hidd_gatts_event_handler(event, gatts_if, param);

    switch (event)
    {
        case ESP_GATTS_CREAT_ATTR_TAB_EVT:
            xinput_find_input_ccc(gatts_if, param);
            break;
        case ESP_GATTS_CONNECT_EVT:
            s_conn_id = param->connect.conn_id;
            break;
        case ESP_GATTS_DISCONNECT_EVT:
            // Cleared here, not on connect: encryption (which triggers the
            // restore) can complete before the GATT connect event arrives.
            s_input_ccc_written = false;
            break;
        case ESP_GATTS_WRITE_EVT:
            if (s_input_ccc_handle != 0 && param->write.handle == s_input_ccc_handle)
            {
                s_input_ccc_written = true;
                ESP_LOGI(XI_TAG, "Host wrote input notifications: 0x%02x",
                    (param->write.len > 0 && param->write.value) ? param->write.value[0] : 0);
            }
            break;
        default:
            break;
    }
}

// Runs in the Bluetooth task on successful encryption.
static void xinput_restore_input_notifications(esp_bd_addr_t bda)
{
    if (s_input_ccc_written || s_input_ccc_handle == 0 || s_hid_gatts_if == ESP_GATT_IF_NONE)
    {
        return;
    }

    // Deliver a host-style CCCD write (notifications on) to the HID handler,
    // which is all it needs to start accepting input reports again.
    static uint8_t notify_on[2] = {0x01, 0x00};
    esp_ble_gatts_cb_param_t write = {0};
    write.write.conn_id = s_conn_id;
    memcpy(write.write.bda, bda, ESP_BD_ADDR_LEN);
    write.write.handle = s_input_ccc_handle;
    write.write.len = sizeof(notify_on);
    write.write.value = notify_on;
    esp_hidd_gatts_event_handler(ESP_GATTS_WRITE_EVT, s_hid_gatts_if, &write);
    ESP_LOGI(XI_TAG, "Re-enabled input notifications for this host.");
}

// Ask for a short connection interval so reports leave promptly. The host may
// refuse or choose another value; the result is logged in the GAP callback.
//
// The maximum must be below the PC's usual 15 ms. ESP-IDF skips the request as
// "already set" when the maximum equals the current interval, which is what
// happened with a 7.5-15 ms request.
static void xinput_request_fast_connection(esp_bd_addr_t bda)
{
    esp_ble_conn_update_params_t params = {0};
    memcpy(params.bda, bda, ESP_BD_ADDR_LEN);
    params.min_int = 0x06;  // 7.5 ms (units of 1.25 ms)
    params.max_int = 0x09;  // 11.25 ms
    params.latency = 0;
    params.timeout = 400;   // 4 s (units of 10 ms)
    esp_err_t err = esp_ble_gap_update_conn_params(&params);
    if (err != ESP_OK)
    {
        ESP_LOGW(XI_TAG, "Connection parameter request failed: %s", esp_err_to_name(err));
    }
}

// XINPUT BLE HIDD callback
void xinput_ble_hidd_cb(void *handler_args, esp_event_base_t base, int32_t id, void *event_data)
{
    esp_hidd_event_t event = (esp_hidd_event_t)id;
    esp_hidd_event_data_t *param = (esp_hidd_event_data_t *)event_data;
    static const char *TAG = "HID_DEV_BLE";

    switch (event) {
    case ESP_HIDD_START_EVENT: {
        ESP_LOGI(TAG, "START");
        esp_hid_ble_gap_adv_start();
        break;
    }
    case ESP_HIDD_CONNECT_EVENT: {
        ESP_LOGI(TAG, "CONNECT");
        break;
    }
    case ESP_HIDD_PROTOCOL_MODE_EVENT: {
        ESP_LOGI(TAG, "PROTOCOL MODE[%u]: %s", param->protocol_mode.map_index, param->protocol_mode.protocol_mode ? "REPORT" : "BOOT");
        break;
    }
    case ESP_HIDD_CONTROL_EVENT: {
        ESP_LOGI(TAG, "CONTROL[%u]: %sSUSPEND", param->control.map_index, param->control.control ? "EXIT_" : "");
        break;
    }
    case ESP_HIDD_OUTPUT_EVENT: {
        //ESP_LOGI(TAG, "OUTPUT[%u]: %8s ID: %2u, Len: %d, Data:", param->output.map_index, esp_hid_usage_str(param->output.usage), param->output.report_id, param->output.length);
        break;
    }
    case ESP_HIDD_FEATURE_EVENT: {
        ESP_LOGI(TAG, "FEATURE[%u]: %8s ID: %2u, Len: %d, Data:", param->feature.map_index, esp_hid_usage_str(param->feature.usage), param->feature.report_id, param->feature.length);
        break;
    }
    case ESP_HIDD_DISCONNECT_EVENT: {
        ESP_LOGI(TAG, "DISCONNECT: %s", esp_hid_disconnect_reason_str(esp_hidd_dev_transport_get(param->disconnect.dev), param->disconnect.reason));
        // The send task keeps running and idles until the next connection.
        // Deleting it here could stop it while it holds a logging or
        // Bluetooth stack lock.
        esp_hid_ble_gap_adv_start();
        break;
    }
    case ESP_HIDD_STOP_EVENT: {
        ESP_LOGI(TAG, "STOP");
        break;
    }
    default:
        break;
    }
    return;
}

// XINPUT GAP BLE event callback
void xinput_ble_gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    const char* TAG = "xinput_ble_gap_cb";

    switch (event) {
    /*
     * SCAN
     * */
    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT: {
        ESP_LOGV(TAG, "BLE GAP EVENT SCAN_PARAM_SET_COMPLETE");
        //SEND_BLE_CB();
        break;
    }
    case ESP_GAP_BLE_SCAN_RESULT_EVT: {
        esp_ble_gap_cb_param_t *scan_result = (esp_ble_gap_cb_param_t *)param;
        switch (scan_result->scan_rst.search_evt) {
        case ESP_GAP_SEARCH_INQ_RES_EVT: {
            //handle_ble_device_result(&scan_result->scan_rst);
            break;
        }
        case ESP_GAP_SEARCH_INQ_CMPL_EVT:
            ESP_LOGV(TAG, "BLE GAP EVENT SCAN DONE: %d", scan_result->scan_rst.num_resps);
            //SEND_BLE_CB();
            break;
        default:
            break;
        }
        break;
    }
    case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT: {
        ESP_LOGV(TAG, "BLE GAP EVENT SCAN CANCELED");
        break;
    }

    /*
     * ADVERTISEMENT
     * */
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        ESP_LOGV(TAG, "BLE GAP ADV_DATA_SET_COMPLETE");
        break;

    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        ESP_LOGV(TAG, "BLE GAP ADV_START_COMPLETE");
        break;

    /*
     * AUTHENTICATION
     * */
    case ESP_GAP_BLE_AUTH_CMPL_EVT:
        if (!param->ble_security.auth_cmpl.success) {
            ESP_LOGE(TAG, "BLE GAP AUTH ERROR: 0x%x", param->ble_security.auth_cmpl.fail_reason);
            ESP_LOGE(TAG, "Encryption failed, so no input is sent on this link. If this repeats, "
                "remove the controller from the PC's Bluetooth devices and pair it again.");
        } else {
            ESP_LOGI(TAG, "BLE GAP AUTH SUCCESS");
            //ble_hid_task_start_up();//todo: this should be on auth_complete (in GAP)
            xinput_restore_input_notifications(param->ble_security.auth_cmpl.bd_addr);
            xinput_request_fast_connection(param->ble_security.auth_cmpl.bd_addr);
            hoja_event_cb(HOJA_EVT_BT, HEVT_BT_CONNECTED, 0x00);
            xinput_start_task();
        }
        break;

    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
        ESP_LOGI(TAG, "Connection params: status %d, interval %u us, latency %u, timeout %u ms",
            param->update_conn_params.status,
            (unsigned int) param->update_conn_params.conn_int * 1250U,
            (unsigned int) param->update_conn_params.latency,
            (unsigned int) param->update_conn_params.timeout * 10U);
        break;

    case ESP_GAP_BLE_KEY_EVT: //shows the ble key info share with peer device to the user.
        //ESP_LOGI(TAG, "BLE GAP KEY type = %s", esp_ble_key_type_str(param->ble_security.ble_key.key_type));
        break;

    case ESP_GAP_BLE_PASSKEY_NOTIF_EVT: // ESP_IO_CAP_OUT
        // The app will receive this evt when the IO has Output capability and the peer device IO has Input capability.
        // Show the passkey number to the user to input it in the peer device.
        //ESP_LOGI(TAG, "BLE GAP PASSKEY_NOTIF passkey:%d", param->ble_security.key_notif.passkey);
        break;

    case ESP_GAP_BLE_NC_REQ_EVT: // ESP_IO_CAP_IO
        // The app will receive this event when the IO has DisplayYesNO capability and the peer device IO also has DisplayYesNo capability.
        // show the passkey number to the user to confirm it with the number displayed by peer device.
        ESP_LOGI(TAG, "BLE GAP NC_REQ passkey:%d", (unsigned int) param->ble_security.key_notif.passkey);
        esp_ble_confirm_reply(param->ble_security.key_notif.bd_addr, true);
        break;

    case ESP_GAP_BLE_PASSKEY_REQ_EVT: // ESP_IO_CAP_IN
        // The app will receive this evt when the IO has Input capability and the peer device IO has Output capability.
        // See the passkey number on the peer device and send it back.
        ESP_LOGI(TAG, "BLE GAP PASSKEY_REQ");
        //esp_ble_passkey_reply(param->ble_security.ble_req.bd_addr, true, 1234);
        break;

    case ESP_GAP_BLE_SEC_REQ_EVT:
        ESP_LOGI(TAG, "BLE GAP SEC_REQ");
        // Send the positive(true) security response to the peer device to accept the security request.
        // If not accept the security request, should send the security response with negative(false) accept value.
        esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
        break;

    default:
        //ESP_LOGV(TAG, "BLE GAP EVENT %s", ble_gap_evt_str(event));
        break;
    }
}

// XInput HID report maps
esp_hid_raw_report_map_t xinput_report_maps[1] = {
    {
        .data = xinput_hid_report_descriptor,
        .len = (uint16_t) XINPUT_HID_REPORT_MAP_LEN
    }
};

uint8_t xinput_hidd_service_uuid128[] = {
        0xEC, 0x67, 0x63, 0x03, 0x3D, 0x9A, 0x42, 0x64, 0xB8, 0x95, 0xAC, 0x1B, 0xE9, 0x9D, 0x63, 0x79,
    };

// Bluetooth App setup data
util_bt_app_params_s xinput_app_params = {
    .ble_hidd_cb        = xinput_ble_hidd_cb,
    .ble_gap_cb         = xinput_ble_gap_cb,
    .ble_gatts_cb       = xinput_gatts_event_handler,
    .bt_mode            = ESP_BT_MODE_BLE,
    .appearance         = ESP_HID_APPEARANCE_GAMEPAD,
    .uuid128            = xinput_hidd_service_uuid128,
};

// Takes in both XINPUT structs and returns if they match.
bool xinput_compare(xi_input_s *one, xi_input_s *two)
{
    bool ret = false;
    ret |= one->buttons_1   != two->buttons_1;
    ret |= one->buttons_2   != two->buttons_2;
    ret |= one->dpad_hat    != two->dpad_hat;

    ret |= one->stick_left_x != two->stick_left_x;
    ret |= one->stick_left_y != two->stick_left_y;

    ret |= one->stick_right_x != two->stick_right_x;
    ret |= one->stick_right_y != two->stick_right_y;

    ret |= one->analog_trigger_l != two->analog_trigger_l;
    ret |= one->analog_trigger_r != two->analog_trigger_r;

    return ret;
}

// Number of notifications sitting in the BLE controller, waiting for the host
// to acknowledge them. The stack's free-buffer count drops when a packet is
// handed to the controller and rises when the controller reports it
// completed. The total is not exported, so it is learned as the largest free
// count seen; until the link has been idle once, this undercounts, which only
// lets reports through sooner.
static uint16_t s_controller_buffers = 0;

static uint16_t xinput_controller_in_flight(void)
{
    uint16_t free_buffers = esp_ble_get_sendable_packets_num();
    if (free_buffers > s_controller_buffers)
    {
        s_controller_buffers = free_buffers;
    }
    return s_controller_buffers - free_buffers;
}

// Send times of reports still waiting for the host's acknowledgement, oldest
// first. The controller completes packets in order, so when fewer packets are
// waiting than are listed here, the oldest entries have been acknowledged.
typedef struct
{
    int64_t sent_us[XINPUT_ACK_TRACK_MAX];
    uint8_t head;
    uint8_t count;

    // Statistics since the last log line.
    uint32_t acked;
    int64_t ack_sum_us;
    int64_t ack_max_us;
} xinput_ack_tracker_s;

static void xinput_ack_reset(xinput_ack_tracker_s *t)
{
    t->head = 0;
    t->count = 0;
}

static void xinput_ack_reset_stats(xinput_ack_tracker_s *t)
{
    t->acked = 0;
    t->ack_sum_us = 0;
    t->ack_max_us = 0;
}

static void xinput_ack_pop(xinput_ack_tracker_s *t, int64_t now_us, bool record)
{
    if (record)
    {
        int64_t age = now_us - t->sent_us[t->head];
        t->acked++;
        t->ack_sum_us += age;
        if (age > t->ack_max_us)
        {
            t->ack_max_us = age;
        }
    }
    t->head = (t->head + 1) % XINPUT_ACK_TRACK_MAX;
    t->count--;
}

// Records acknowledgements seen since the last call. Resolution is one send
// period.
static void xinput_ack_update(xinput_ack_tracker_s *t, uint16_t in_flight, int64_t now_us)
{
    while (t->count > in_flight)
    {
        xinput_ack_pop(t, now_us, true);
    }
}

static void xinput_ack_push(xinput_ack_tracker_s *t, int64_t now_us)
{
    if (t->count == XINPUT_ACK_TRACK_MAX)
    {
        // Only possible while the buffer total is still undercounted.
        xinput_ack_pop(t, now_us, false);
    }
    t->sent_us[(t->head + t->count) % XINPUT_ACK_TRACK_MAX] = now_us;
    t->count++;
}

void xinput_bt_sendinput_task(void * param)
{
    const char* TAG = "xinput_bt_sendinput_task";
    ESP_LOGI(TAG, "Starting input task loop.");

    xi_input_s xi_input = {0};
    xi_input_s xi_input_last = {0};
    uint8_t xi_buffer[XI_HID_LEN];

    const TickType_t period = (pdMS_TO_TICKS(XINPUT_SEND_PERIOD_MS) > 0) ? pdMS_TO_TICKS(XINPUT_SEND_PERIOD_MS) : 1;
    const TickType_t refresh = (pdMS_TO_TICKS(XINPUT_REFRESH_MS) > 0) ? pdMS_TO_TICKS(XINPUT_REFRESH_MS) : 1;
    const TickType_t stats_period = pdMS_TO_TICKS(XINPUT_STATS_MS);
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_send = last_wake;
    TickType_t last_stats = last_wake;
    // Send the current state as soon as a connection is ready.
    bool force_send = true;

    // Counters for the periodic link log.
    uint32_t sent = 0;
    uint32_t held_back = 0;
    uint32_t send_errors = 0;
    uint16_t max_in_flight = 0;
    // When the report now due first became due, for the hold-time statistic.
    bool was_due = false;
    int64_t due_since_us = 0;
    int64_t hold_sum_us = 0;
    xinput_ack_tracker_s acks = {0};

    for(;;)
    {
        TickType_t now = xTaskGetTickCount();

        if (!esp_hidd_dev_connected(xinput_app_params.hid_dev))
        {
            force_send = true;
            was_due = false;
            last_stats = now;
            sent = held_back = send_errors = 0;
            max_in_flight = 0;
            hold_sum_us = 0;
            xinput_ack_reset(&acks);
            xinput_ack_reset_stats(&acks);
            vTaskDelayUntil(&last_wake, period);
            continue;
        }

        int64_t now_us = esp_timer_get_time();
        uint16_t in_flight = xinput_controller_in_flight();
        xinput_ack_update(&acks, in_flight, now_us);

        hoja_analog_cb();
        hoja_button_remap_process();
        xi_input.stick_left_x       = hoja_analog_data.ls_x << 4;
        xi_input.stick_left_y       = hoja_analog_data.ls_y << 4;
        xi_input.stick_right_x      = hoja_analog_data.rs_x << 4;
        xi_input.stick_right_y      = hoja_analog_data.rs_y << 4;

        xi_input.analog_trigger_l   = hoja_analog_data.lt_a << 4;
        xi_input.analog_trigger_r   = hoja_analog_data.rt_a << 4;

        xi_input.bumper_l           = hoja_processed_buttons.trigger_l;
        xi_input.bumper_r           = hoja_processed_buttons.trigger_r;

        xi_input.button_back        = hoja_processed_buttons.button_select;
        xi_input.button_menu        = hoja_processed_buttons.button_start;

        xi_input.button_stick_l     = hoja_processed_buttons.button_stick_left;
        xi_input.button_stick_r     = hoja_processed_buttons.button_stick_right;

        xi_input.button_a           = hoja_processed_buttons.button_down;
        xi_input.button_b           = hoja_processed_buttons.button_right;
        xi_input.button_x           = hoja_processed_buttons.button_left;
        xi_input.button_y           = hoja_processed_buttons.button_up;
        
        uint8_t lr = (1 - hoja_processed_buttons.dpad_left) + hoja_processed_buttons.dpad_right;
        uint8_t ud = (1 - hoja_processed_buttons.dpad_down) + hoja_processed_buttons.dpad_up;
        xi_input.dpad_hat = util_get_dpad_hat(HAT_MODE_XINPUT, lr, ud);

        bool due = force_send ||
            xinput_compare(&xi_input, &xi_input_last) ||
            (now - last_send) >= refresh;

        if (due)
        {
            if (!was_due)
            {
                was_due = true;
                due_since_us = now_us;
            }
            if (in_flight > max_in_flight)
            {
                max_in_flight = in_flight;
            }

            // With fewer controller buffers than the limit, a full controller
            // would push reports into the L2CAP queue instead.
            uint16_t limit = XINPUT_MAX_IN_FLIGHT;
            if (s_controller_buffers > 0 && s_controller_buffers < limit)
            {
                limit = s_controller_buffers;
            }

            if (in_flight >= limit)
            {
                // Link busy: try again next period with the newest state.
                held_back++;
            }
            else
            {
                memcpy(xi_buffer, &xi_input, XI_HID_LEN);
                if (esp_hidd_dev_input_set(xinput_app_params.hid_dev, 0, XI_INPUT_REPORT_ID, xi_buffer, XI_HID_LEN) == ESP_OK)
                {
                    // Only a report the stack accepted counts as sent; after a
                    // failure the state is retried until one goes through.
                    memcpy(&xi_input_last, &xi_input, sizeof(xi_input_s));
                    last_send = now;
                    force_send = false;
                    sent++;
                    hold_sum_us += now_us - due_since_us;
                    was_due = false;
                    xinput_ack_push(&acks, now_us);
                }
                else
                {
                    send_errors++;
                }
            }
        }
        else
        {
            // The input went back to what the host already has.
            was_due = false;
        }

        if ((now - last_stats) >= stats_period)
        {
            // held: average time a due report waited before it was sent.
            // to ack: average and longest time from handing a report to the
            // controller until the host acknowledged it.
            ESP_LOGI(TAG, "Last %u s: sent %lu, held back %lu, errors %lu, max waiting %u of %u buffers, "
                "held avg %lu ms, to ack avg %lu ms max %lu ms",
                (unsigned int) (XINPUT_STATS_MS / 1000),
                (unsigned long) sent, (unsigned long) held_back, (unsigned long) send_errors,
                (unsigned int) max_in_flight, (unsigned int) s_controller_buffers,
                (unsigned long) (sent ? hold_sum_us / sent / 1000 : 0),
                (unsigned long) (acks.acked ? acks.ack_sum_us / acks.acked / 1000 : 0),
                (unsigned long) (acks.ack_max_us / 1000));
            last_stats = now;
            sent = held_back = send_errors = 0;
            max_in_flight = 0;
            hold_sum_us = 0;
            xinput_ack_reset_stats(&acks);
        }

        // At most one report per period, on a steady cadence.
        vTaskDelayUntil(&last_wake, period);
    }
}

void xinput_start_task(void)
{
    // Created once. The task idles while disconnected, so a reconnect or a
    // repeated encryption event needs nothing more.
    if (xinput_bt_task_handle == NULL)
    {
        xTaskCreatePinnedToCore(xinput_bt_sendinput_task, "xinput_bt_task", XINPUT_TASK_STACK_SIZE, NULL, 0, &xinput_bt_task_handle, HOJA_CORE_CPU);
    }
}

void xinput_stop_task(void)
{
    if (xinput_bt_task_handle)
    {
        vTaskDelete(xinput_bt_task_handle);
        xinput_bt_task_handle = NULL;
    }
}

esp_hid_device_config_t xinput_hidd_config = {
    .vendor_id  = HID_VEND_XINPUT,
    .product_id = HID_PROD_XINPUT,
    .version    = 0x0000,
    .device_name = "XInput BLE Gamepad",
    .manufacturer_name = "HHL",
    .serial_number = "000000",
    .report_maps    = xinput_report_maps,
    .report_maps_len = 1,
};

// Public Functions
hoja_err_t core_bt_xinput_start(void)
{
    const char* TAG = "core_bt_xinput_start";
    esp_err_t ret;
    hoja_err_t err = HOJA_OK;

    err = util_bluetooth_init(loaded_settings.xinput_client_bt_address);
    err = util_bluetooth_register_app(&xinput_app_params, &xinput_hidd_config, true);
    return err;
}

void core_bt_xinput_stop(void)
{
    const char* TAG = "core_bt_xinput_stop";

    ESP_LOGI(TAG, "Stopping core...");
    util_bluetooth_deinit();
}