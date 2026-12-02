#include <lvgl.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <SPI.h>
#include <esp_timer.h>

// Display config
#define SCREEN_WIDTH    240
#define SCREEN_HEIGHT   320
#define BUF_LINES       80       // tune for RAM/FPS

// Touch config
#define TOUCH_CS        33
#define TOUCH_IRQ       36
#define XPT2046_MOSI    32
#define XPT2046_MISO    39
#define XPT2046_CLK     25
#define TOUCH_ROTATION  0

// UART to Arduino
#define UART_BAUD       9600
#define UART_TX_PIN     22
#define UART_RX_PIN     35
#define UART_PORT       Serial2

// Globals
static lv_color_t draw_buf[SCREEN_WIDTH * BUF_LINES];
static lv_display_t* disp;
static lv_indev_t*   indev_touch;

TFT_eSPI tft;
SPIClass touchscreenSPI = SPIClass(VSPI);
XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);

// UI elements
static lv_obj_t* level_cont[3];
static lv_obj_t* volume_label[3];
static lv_obj_t* level_bar[3]; 
static lv_obj_t* status_name[3];
static lv_obj_t* status_value[3];
static lv_obj_t* bottom_btn;
static lv_obj_t* bottom_btn_label;
static lv_obj_t* mode_btn;
static lv_obj_t* mode_btn_label;

static bool manual_mode = false;
static int cycle = -1;

static float max_volume[3] = { 1000.0f, 500.0f, 1000.0f }; // mL max per channel
static const char* units = "mL";

const char* btns_ok_cancel[] = {"OK", "Cancel", ""};
const char* btns_continue_cancel[] = {"Continue", "Cancel", ""};
const char* btns_ok[] = {"OK", ""};
const char* btns_done[] = {"Done", ""};

//LVGL display flush
static void my_disp_flush(lv_display_t * d, const lv_area_t * area, uint8_t * px_map) {
  uint16_t x = area->x1;
  uint16_t y = area->y1;
  uint16_t w = area->x2 - area->x1 + 1;
  uint16_t h = area->y2 - area->y1 + 1;
  tft.startWrite();
  tft.setAddrWindow(x, y, w, h);
  tft.pushColors(reinterpret_cast<uint16_t*>(px_map), w * h, true);
  tft.endWrite();
  lv_display_flush_ready(d);
}

// LVGL tick
static void lvgl_tick_cb(void* /*arg*/) { lv_tick_inc(5); }
static esp_timer_handle_t lvgl_timer = nullptr;

//Touch -> LVGL
static void indev_touch_read(lv_indev_t* indev, lv_indev_data_t* data) {
  (void)indev;
  if (ts.tirqTouched() && ts.touched()) {
    TS_Point p = ts.getPoint();
    int x = map(p.x, 200, 3700, 0, SCREEN_WIDTH);
    int y = map(p.y, 240, 3800, 0, SCREEN_HEIGHT);
    data->state = LV_INDEV_STATE_PRESSED;
    data->point.x = x;
    data->point.y = y;
  } else {
    data->state = LV_INDEV_STATE_RELEASED;
  }
}

//UART helper
static inline void send_command(const char* s) {
  UART_PORT.print('<');
  UART_PORT.print(s);
  UART_PORT.print('>');
  UART_PORT.print('\n');
  Serial.printf("UART sent: <%s>\n", s);
}

//Popup button handler (LVGL 9.x) 
static void popup_btn_handler(lv_event_t* e) {
  lv_obj_t* btn  = (lv_obj_t*) lv_event_get_target(e);   // the actual button
  lv_obj_t* footer = lv_obj_get_parent(btn);             // the footer container
  lv_obj_t* mbox = lv_obj_get_parent(footer);            // the actual message box root

  // Get button label text
  lv_obj_t* label = lv_obj_get_child(btn, 0);
  String btn_txt = label ? String(lv_label_get_text(label)) : "";

  if (btn_txt && btn_txt[0]) {
    Serial.printf("Popup button pressed: %s\n", btn_txt.c_str());

    if      (btn_txt.equals("Yes"))    send_command("POPUP:Yes");
    else if (btn_txt.equals("No"))     send_command("POPUP:No");
    else if (btn_txt.equals("OK"))     send_command("POPUP:OK");
    else if (btn_txt.equals("Continue")) send_command("POPUP:Continue");
    else if (btn_txt.equals("Done"))   send_command("POPUP:Done");
    else if (btn_txt.equals("Cancel")) send_command("POPUP:Cancel");
  }

  // Close the message box
  lv_msgbox_close_async(mbox);
}

// Create Popup Window
static void show_popup(const char* title, const char* text, const char* btns[]) {
  lv_obj_t* mbox = lv_msgbox_create(NULL);
  lv_msgbox_add_title(mbox, title);
  lv_msgbox_add_text(mbox, text);

  // Add footer buttons one by one
  for (int i = 0; btns[i] && btns[i][0]; i++) {
    lv_obj_t* btn = lv_msgbox_add_footer_button(mbox, btns[i]);
    lv_obj_add_event_cb(btn, popup_btn_handler, LV_EVENT_CLICKED, NULL);
  }

  lv_obj_center(mbox);

  #ifdef LV_OBJ_FLAG_MODAL
    lv_obj_add_flag(mbox, LV_OBJ_FLAG_MODAL);
  #endif

  lv_obj_set_style_bg_color(mbox, lv_color_hex(0x1e1e1e), 0);
  lv_obj_set_style_text_color(mbox, lv_color_hex(0xffffff), 0);
  lv_obj_set_width(mbox, 200);
}

// Bottom button handler
static void on_bottom_btn(lv_event_t* e) {
  LV_UNUSED(e);
  static bool running = false;
  
  if (!manual_mode) {
    if (!running) {
      send_command("START_FILTER");
      delay(100);
      lv_label_set_text(bottom_btn_label, "Stop Filtering");
      if (cycle == -1) {
        show_popup("Before Starting", "Fill buffer reservoir", btns_ok_cancel);
      }
    } else {
      send_command("STOP_FILTER");
      lv_label_set_text(bottom_btn_label, "Start Filtering");
    }
  } else {
    if (!running) {
      send_command("START_PUMP");
      lv_label_set_text(bottom_btn_label, "Stop Pump");
    } else {
      send_command("STOP_PUMP");
      lv_label_set_text(bottom_btn_label, "Start Pump");
    }
  }
  running = !running;
}

// Mode button handler
static void on_mode_btn(lv_event_t* e) {
  LV_UNUSED(e);
  manual_mode = !manual_mode;

  if (manual_mode) {
    lv_label_set_text(mode_btn_label, "Manual");
    // Reset bottom button to manual wording
    lv_label_set_text(bottom_btn_label, "Start Pump");

    // Enable buttons
    for (int i = 0; i < 3; i++) {
      lv_obj_clear_state(lv_obj_get_parent(status_name[i]), LV_STATE_DISABLED);
    }
  } else {
    lv_label_set_text(mode_btn_label, "Pre-Programmed");
    // Reset bottom button to pre-programmed wording
    lv_label_set_text(bottom_btn_label, "Start Filtering");

    // Disable buttons so they look static
    for (int i = 0; i < 3; i++) {
      lv_obj_add_state(lv_obj_get_parent(status_name[i]), LV_STATE_DISABLED);
    }
  }
}

// Channel button handler
static void channel_btn_handler(lv_event_t* e) {
  intptr_t idx = (intptr_t)lv_event_get_user_data(e);  // recover channel index

  // Send a UART command based on which channel was pressed
  switch (idx) {
    case 0:
      send_command("WASTE_TARE");
      break;
    case 1:
      send_command("SAMPLE_TARE");
      break;
    case 2:
      send_command("BUFFER_TARE");
      break;
  }

  Serial.printf("Channel %d button pressed\n", (int)idx);
}

// Status button handler
static void status_btn_handler(lv_event_t* e) {
  if (!manual_mode) return;

  intptr_t idx = (intptr_t)lv_event_get_user_data(e);
  const char* current = lv_label_get_text(status_value[idx]);

  switch (idx) {
    case 0: //Stage
      if (strcmp(current, "Idle") == 0) {
        cycle = 0;
        send_command("Prime");
        lv_label_set_text(status_value[idx], "Prime");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0xffffff), 0); // white
      } else if (strcmp(current, "Prime") == 0) {
        cycle = 1;
        send_command("Cycle: 1");
        lv_label_set_text(status_value[idx], "Sample");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x00ff00), 0); // green
      } else if (strcmp(current, "Sample") == 0) {
        cycle = 2;
        send_command("Cycle: 2");
        lv_label_set_text(status_value[idx], "Wash 1");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x008ecc), 0); // blue
      } else if (strcmp(current, "Wash 1") == 0) {
        cycle = 3;
        send_command("Cycle: 3");
        lv_label_set_text(status_value[idx], "Wash 2");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x008ecc), 0); // blue
      } else if (strcmp(current, "Wash 2") == 0) {
        cycle = 4;
        send_command("Cycle: 4");
        lv_label_set_text(status_value[idx], "Wash 3");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x008ecc), 0); // blue
      } else if (strcmp(current, "Wash 3") == 0) {
        cycle = -1;
        send_command("Idle");
        lv_label_set_text(status_value[idx], "Idle");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0xff3333), 0); // red
      }
      break;

    case 1: //BP Valve (BP vlv)
      if (strcmp(current, "Open") == 0) {
        send_command("ValveToFilter");
        lv_label_set_text(status_value[idx], "Filtering");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x00ff00), 0); // green
      } else if (strcmp(current, "Filtering") == 0) {
        send_command("OpenValve");
        lv_label_set_text(status_value[idx], "Open");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0xffffff), 0); // default white
      }
      break;

    case 2:  //Inlet Valve (nlt vlv)
      if (strcmp(current, "Open") == 0) {
        send_command("BufferOnly");
        lv_label_set_text(status_value[idx], "Buffer");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x9866c7), 0); // purple
      } else if (strcmp(current, "Buffer") == 0) {
        send_command("SampleOnly");
        lv_label_set_text(status_value[idx], "Sample");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x00ff00), 0); // green
      } else if (strcmp(current, "Sample") == 0) {
        send_command("SampleAndBuffer");
        lv_label_set_text(status_value[idx], "Open");
        lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0xffffff), 0); // default white
      }
      break;
  }
}

// UI Construction
static void ui_build() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x101214), 0);
  lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

  // Make a scrollable content container
  lv_obj_t* content = lv_obj_create(scr);
  lv_obj_set_size(content, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_style_bg_opa(content, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(content, 0, 0);
  lv_obj_set_flex_flow(content, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(content, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
  lv_obj_set_style_pad_all(content, 6, 0);
  lv_obj_set_style_pad_row(content, 6, 0);
  lv_obj_set_scroll_dir(content, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(content, LV_SCROLLBAR_MODE_AUTO);


  // STATUS ROW
  lv_obj_t* status_row = lv_obj_create(content);
  lv_obj_set_width(status_row, LV_PCT(100));  // only set width
  lv_obj_set_height(status_row, LV_SIZE_CONTENT); // let height expand
  lv_obj_set_style_bg_opa(status_row, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(status_row, 0, 0);
  lv_obj_set_flex_flow(status_row, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(status_row, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_all(status_row, 4, 0);   // padding around buttons
  lv_obj_set_scroll_dir(status_row, LV_DIR_NONE);

  for (int i = 0; i < 3; i++) {
    // Create button
    lv_obj_t* status_btn = lv_btn_create(status_row);
    lv_obj_set_width(status_btn, LV_PCT(30));
    lv_obj_set_height(status_btn, LV_SIZE_CONTENT);  // auto height
    lv_obj_set_style_pad_all(status_btn, 4, 0);      // padding inside button
    lv_obj_set_style_radius(status_btn, 6, 0);
    lv_obj_set_style_bg_color(status_btn, lv_color_hex(0x2d2d2d), 0);
    lv_obj_set_style_border_width(status_btn, 0, 0);
    lv_obj_set_flex_flow(status_btn, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(status_btn, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    // Name label
    status_name[i] = lv_label_create(status_btn);
    lv_label_set_text(status_name[i], (i==0) ? "Stage:" : (i==1) ? "BP vlv:" : "nlt vlv:");
    lv_obj_set_style_text_color(status_name[i], lv_color_hex(0xb0b8c0), 0);

    // Value label
    status_value[i] = lv_label_create(status_btn);
    lv_label_set_text(status_value[i], (i==0) ? "Idle" : "Open");
    lv_obj_set_style_text_color(status_value[i], lv_color_hex(0xff3333), 0);

    // Event handler
    lv_obj_add_event_cb(status_btn, status_btn_handler, LV_EVENT_CLICKED, (void*)i);

    lv_obj_add_state(status_btn, LV_STATE_DISABLED);
  }


  // LEVEL ROW
  lv_obj_t* row = lv_obj_create(content);
  lv_obj_set_size(row, LV_PCT(100), 240);
  lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(row, 0, 0);
  lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
  lv_obj_set_style_pad_column(row, 6, 0);
  lv_obj_set_scroll_dir(row, LV_DIR_NONE);

  static lv_style_t style_cont, style_title, style_value;
  lv_style_init(&style_cont);
  lv_style_set_radius(&style_cont, 12);
  lv_style_set_bg_color(&style_cont, lv_color_hex(0x1f2428));
  lv_style_set_bg_opa(&style_cont, LV_OPA_COVER);
  lv_style_set_pad_all(&style_cont, 6);
  lv_style_set_border_width(&style_cont, 0);

  lv_style_init(&style_title);
  lv_style_set_text_color(&style_title, lv_color_hex(0xb0b8c0));
  lv_style_set_text_font(&style_title, &lv_font_montserrat_14);

  lv_style_init(&style_value);
  lv_style_set_text_color(&style_value, lv_color_hex(0xffffff));
  lv_style_set_text_font(&style_value, &lv_font_montserrat_10);

  for (int i = 0; i < 3; i++) {
    // Column container for each channel
    level_cont[i] = lv_obj_create(row);
    lv_obj_add_style(level_cont[i], &style_cont, 0);
    lv_obj_set_size(level_cont[i], LV_PCT(30), LV_PCT(100));
    lv_obj_set_flex_flow(level_cont[i], LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(level_cont[i], LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
    lv_obj_set_scroll_dir(level_cont[i], LV_DIR_NONE);

    // Title
    lv_obj_t* title = lv_label_create(level_cont[i]);
    lv_obj_add_style(title, &style_title, 0);
    lv_label_set_text(title, (i==0) ? "Waste" : (i==1) ? "Sample" : "Buffer");

    // Value text
    volume_label[i] = lv_label_create(level_cont[i]);
    lv_obj_add_style(volume_label[i], &style_value, 0);
    lv_label_set_text(volume_label[i], "0.0 mL");
    lv_obj_set_style_text_align(volume_label[i], LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(volume_label[i], LV_ALIGN_CENTER, 0, 0);

    // Holder (for centering vertical bar)
    lv_obj_t* holder = lv_obj_create(level_cont[i]);
    lv_obj_set_size(holder, 28, LV_PCT(50));
    lv_obj_set_style_bg_opa(holder, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(holder, 0, 0);
    lv_obj_set_flex_flow(holder, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(holder, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_scroll_dir(holder, LV_DIR_NONE);

    // LVGL BAR (vertical)
    level_bar[i] = lv_bar_create(holder);
    lv_obj_set_size(level_bar[i], 12, LV_PCT(100));        // tall => vertical
    lv_obj_align(level_bar[i], LV_ALIGN_BOTTOM_MID, 0, 0);                           // center in holder
    lv_bar_set_mode(level_bar[i], LV_BAR_MODE_NORMAL);
    lv_bar_set_range(level_bar[i], 0, (int)max_volume[i]); // per-channel range
    lv_bar_set_value(level_bar[i], 0, LV_ANIM_OFF);

    // Style bar: main (track) + indicator (fill)
    lv_obj_set_style_radius(level_bar[i], 6, LV_PART_MAIN);
    lv_obj_set_style_bg_color(level_bar[i], lv_color_hex(0x2a3137), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(level_bar[i], LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(level_bar[i], 0, LV_PART_MAIN);

    lv_obj_set_style_radius(level_bar[i], 6, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(level_bar[i], lv_color_hex(0x4cd964), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(level_bar[i], LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_border_width(level_bar[i], 0, LV_PART_INDICATOR);

    // Inline Run/Stop button
    lv_obj_t* ch_btn = lv_btn_create(level_cont[i]);
    lv_obj_set_size(ch_btn, 48, 24);
    lv_obj_set_style_radius(ch_btn, 6, 0);
    lv_obj_set_style_bg_color(ch_btn, lv_color_hex(0x374151), 0);
    lv_obj_set_style_border_width(ch_btn, 0, 0);
    lv_obj_set_scroll_dir(ch_btn, LV_DIR_NONE);

    lv_obj_t* btn_label = lv_label_create(ch_btn);
    lv_label_set_text(btn_label, "Tare");
    lv_obj_center(btn_label);

    // Pass channel index via user_data
    lv_obj_add_event_cb(ch_btn, channel_btn_handler, LV_EVENT_CLICKED, (void*)i);
  }

  // BOTTOM BUTTON
  bottom_btn = lv_btn_create(content);
  lv_obj_set_size(bottom_btn, LV_PCT(96), 40);
  lv_obj_set_style_radius(bottom_btn, 10, 0);
  lv_obj_set_style_bg_color(bottom_btn, lv_color_hex(0x374151), 0);
  lv_obj_set_style_border_width(bottom_btn, 0, 0);
  lv_obj_set_scroll_dir(bottom_btn, LV_DIR_NONE);
  lv_obj_add_event_cb(bottom_btn, on_bottom_btn, LV_EVENT_CLICKED, nullptr);

  bottom_btn_label = lv_label_create(bottom_btn);
  lv_label_set_text(bottom_btn_label, "Start Filtering");
  lv_obj_center(bottom_btn_label);

  // MODE BUTTON
  mode_btn = lv_btn_create(content);
  lv_obj_set_size(mode_btn, LV_PCT(96), 36);
  lv_obj_set_style_radius(mode_btn, 10, 0);
  lv_obj_set_style_bg_color(mode_btn, lv_color_hex(0x6b7280), 0); // gray-ish
  lv_obj_set_style_border_width(mode_btn, 0, 0);
  lv_obj_add_event_cb(mode_btn, on_mode_btn, LV_EVENT_CLICKED, nullptr);

  mode_btn_label = lv_label_create(mode_btn);
  lv_label_set_text(mode_btn_label, "Pre-Programmed");
  lv_obj_center(mode_btn_label);
}

// Helpers
static void set_volume(uint8_t idx, float value_ml) {
  if (idx > 2) return;

  // clamp and update text
  float cap = (max_volume[idx] > 0.0f) ? max_volume[idx] : 1.0f;
  if (value_ml < 0.0f) value_ml = 0.0f;
  if (value_ml > cap)  value_ml = cap;

  char buf[24];
  snprintf(buf, sizeof(buf), "%.1f %s", value_ml, units);
  lv_label_set_text(volume_label[idx], buf);

  // update bar (animate)
  int maxv = (int)(cap + 0.5f);
  int v    = (int)(value_ml + 0.5f);
  lv_bar_set_range(level_bar[idx], 0, maxv);     // keep range in sync
  lv_bar_set_value(level_bar[idx], v, LV_ANIM_ON);
}

// UART message handler
static void handle_uart_message(const char* msg) {
  // Expect messages like "STAGE:RUNNING", "BPVLV:IDLE", "NLTVLV:ERROR"
  const char* colon = strchr(msg, ':');
  if (!colon) return;

  String key   = String(msg).substring(0, colon - msg);
  String value = String(colon + 1);

  int idx = -1;
  if (key.equalsIgnoreCase("STAGE"))   idx = 0;
  if (key.equalsIgnoreCase("BPVLV"))   idx = 1;
  if (key.equalsIgnoreCase("NLTVLV"))  idx = 2;

  int scale = -1;
  if (key.equalsIgnoreCase("WASTE"))    scale = 0;
  if (key.equalsIgnoreCase("SAMPLE"))   scale = 1;
  if (key.equalsIgnoreCase("BUFFER"))   scale = 2;

  bool pump = false;
  if (key.equalsIgnoreCase("PUMP"))   pump = true;

  bool system = false;
  if (key.equalsIgnoreCase("SYSTEM"))   system = true;

  bool user_input = false;
  if (key.equalsIgnoreCase("USER_INPUT")) user_input = true;

  bool update = false;
  if (key.equalsIgnoreCase("UPDATE")) update = true;

  bool comm = false;
  if (key.equalsIgnoreCase("COMM")) comm = true;

  if (idx >= 0) {

    // Color based on state
    if (value.equalsIgnoreCase("PRIMING")) {
      lv_label_set_text(status_value[idx], "Prime");
      lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0xffffff), 0); // white
    } else if (value.equalsIgnoreCase("IDLE")) {
      lv_label_set_text(status_value[idx], "Idle");
      lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0xff3333), 0); // red
    } else if (value.equalsIgnoreCase("SAMPLE")) {
      lv_label_set_text(status_value[idx], "Sample");
      lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x00ff00), 0); // green
    } else if (value.equalsIgnoreCase("WASH 1") || value.equalsIgnoreCase("WASH 2") || value.equalsIgnoreCase("WASH 3")) {
      lv_label_set_text(status_value[idx], value.c_str());
      lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x008ecc), 0); // blue
    } else if (value.equalsIgnoreCase("BUFFER")) {
      lv_label_set_text(status_value[idx], value.c_str());
      lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0x9866c7), 0); // purple
    } else if (value.equalsIgnoreCase("ERROR")) {
      lv_label_set_text(status_value[idx], value.c_str());
      lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0xffff00), 0); // yellow
    } else {
      lv_label_set_text(status_value[idx], value.c_str());
      lv_obj_set_style_text_color(status_value[idx], lv_color_hex(0xffffff), 0); // default white
    }

    Serial.printf("Status[%d] updated: %s -> %s\n", idx, key.c_str(), value.c_str());

  } else if (scale >= 0) {
    set_volume(scale, value.toFloat());

  } else if (user_input) {
    
    if (value.equalsIgnoreCase("ADD_SAMPLE")) {
      show_popup("Waiting for sample", "Add your sample to the sample reservoir", btns_continue_cancel);
    } else if (value.equalsIgnoreCase("EMPTY_WASTE")) {
      show_popup("Waste Full", "Empty the waste container", btns_continue_cancel);
    } else if (value.equalsIgnoreCase("FILL_BUFFER")) {
      show_popup("Buffer Reservoir Empty", "Fill the buffer reservoir", btns_continue_cancel);
    } else if (value.equalsIgnoreCase("CONCENTRATED")) {
      show_popup("Done", "Your sample ", btns_done);
    } else if (value.equalsIgnoreCase("SAMPLE_FULL")) {
      show_popup("Sample Full", "Empty or filter sample before adding more to reservoir", btns_ok);
    } else if (value.equalsIgnoreCase("STOP_PROGRAM")) {
      lv_label_set_text(bottom_btn_label, "Start Filtering");
      show_popup("Manual Interrupt Detected", "The pump was stopped or not responding", btns_ok);
    } else if (value.equalsIgnoreCase("STOP_MANUAL")) {
      lv_label_set_text(bottom_btn_label, "Start Pump");
    }
    
  } else if (update) {
    if (value.equalsIgnoreCase("BPVLV")) {
      const char* text = lv_label_get_text(status_value[1]);

      if (strcasecmp(text, "Filtering") == 0) {
      send_command("TMP");
      } else if (strcasecmp(text, "Open") == 0) {
        send_command("TMPOFF");
      }
    }
  } else if (comm) {
    if (value.equalsIgnoreCase("CHECK")) {
      send_command("COMM:READY");
    }
  } else if (system) {
    if (value.equalsIgnoreCase("RUNNING")) {

    } else if (value.equalsIgnoreCase("SAMPLE_ERR")) {
      Serial.println("I'm running this section of code because I hate Rodger");
      lv_label_set_text(bottom_btn_label, "Start Filtering");
      show_popup("Sample Scale Error", "Sample scale not responding", btns_ok);
    } else if (value.equalsIgnoreCase("WASTE_ERR")) {
      lv_label_set_text(bottom_btn_label, "Start Filtering");
      show_popup("Waste Scale Error", "Waste scale not responding", btns_ok);
    } else if (value.equalsIgnoreCase("BUFFER_ERR")) {
      lv_label_set_text(bottom_btn_label, "Start Filtering");
      show_popup("Buffer Scale Error", "Buffer scale not responding", btns_ok);
    }
  }
}


void setup() {
  Serial.begin(115200);

  UART_PORT.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  Serial.println("UART ready.");

  tft.init();
  tft.setRotation(0); // was 0
  tft.fillScreen(TFT_BLACK);

  touchscreenSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, TOUCH_CS);
  ts.begin(touchscreenSPI);
  ts.setRotation(TOUCH_ROTATION);

  lv_init();

  esp_timer_create_args_t lvgl_timer_args = {};
  lvgl_timer_args.callback = &lvgl_tick_cb;
  lvgl_timer_args.dispatch_method = ESP_TIMER_TASK;
  lvgl_timer_args.name = "lvgl_tick";
  if (esp_timer_create(&lvgl_timer_args, &lvgl_timer) == ESP_OK) {
    esp_timer_start_periodic(lvgl_timer, 5000);
  }

  disp = lv_display_create(SCREEN_WIDTH, SCREEN_HEIGHT);
  lv_display_set_flush_cb(disp, my_disp_flush);
  lv_display_set_buffers(disp, draw_buf, nullptr, sizeof(draw_buf),
                         LV_DISPLAY_RENDER_MODE_PARTIAL);

  indev_touch = lv_indev_create();
  lv_indev_set_type(indev_touch, LV_INDEV_TYPE_POINTER);
  lv_indev_set_read_cb(indev_touch, indev_touch_read);

  ui_build();

  // Random initial display values
  set_volume(0, 120);
  set_volume(1, 260);
  set_volume(2, 410);

  Serial.println("Setup complete.");
}

uint32_t last_anim = 0;
static String uartBuffer = "";
void loop() {
  lv_timer_handler();

  // UART receive handling
    while (UART_PORT.available()) {
    char c = UART_PORT.read();
    if (c == '\r') continue;
    if (c == '\n') {
      uartBuffer.trim();
      if (uartBuffer.length() > 0) {
        handle_uart_message(uartBuffer.c_str());
      }
      uartBuffer = "";  // reset buffer
    } else {
      uartBuffer += c;
    }
  }
}
