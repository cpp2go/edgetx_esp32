/*
 * Copyright (C) EdgeTX
 *
 * Based on code named
 *   opentx - https://github.com/opentx/opentx
 *   th9x - http://code.google.com/p/th9x
 *   er9x - http://code.google.com/p/er9x
 *   gruvin9x - http://code.google.com/p/gruvin9x
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include "hal/adc_driver.h"
#include "hal/storage.h"
#include "hal/abnormal_reboot.h"
#include "hal/usb_driver.h"
#include "hal/audio_driver.h"

#include "edgetx.h"
#include "lua/lua_states.h"
#if defined(UI_FRAME_PROFILER)
#include "ui_profiler.h"
#endif
#if defined(COLORLCD)
#include "LvglWrapper.h"
#include "view_main.h"
#include "startup_shutdown.h"
#include "theme_manager.h"
#include "etx_lv_theme.h"
#if defined(LUA)
#include "standalone_lua.h"
#endif
#endif

#if defined(ESP_PLATFORM) && !defined(SIMU)
#include "os/sleep.h"
#endif

#if defined(CLI)
#include "cli.h"
#endif

#if defined(USB_SERIAL) && (!defined(ESP_PLATFORM) || defined(CONFIG_TINYUSB_CDC_ENABLED))
#define USB_SERIAL_AVAILABLE
#endif

#if defined(LUA)
#include "lua/lua_event.h"
#endif

#if defined(AUDIO)
uint8_t currentSpeakerVolume = 255;
uint8_t requiredSpeakerVolume = 255;
#if defined(AUDIO_HP_DETECT_PIN)
bool hpDetected = false;
#endif
#endif

uint8_t currentBacklightBright = 0;
uint8_t requiredBacklightBright = 0;
uint8_t mainRequestFlags = 0;

static bool _usbDisabled = false;

#if defined(COLORLCD)
static Menu* _usbMenu = nullptr;

void closeUsbMenu()
{
  if (_usbMenu && !usbPlugged()) {
    // USB has been unplugged meanwhile
    _usbMenu->deleteLater();
  }
}

void openUsbMenu()
{
  if (_usbMenu || _usbDisabled) return;

  _usbMenu = new Menu();

  _usbMenu->setCloseHandler([]() { _usbMenu = nullptr; });

  _usbMenu->setCancelHandler([]() {
    if (usbPlugged() && (getSelectedUsbMode() == USB_UNSELECTED_MODE)) {
      TRACE("disable USB");
      _usbDisabled = true;
    }
  });

  _usbMenu->setTitle("USB");
  _usbMenu->addLine(STR_USB_JOYSTICK, [] {
    TRACE("USB set joystick");
    setSelectedUsbMode(USB_JOYSTICK_MODE);
  });
  _usbMenu->addLine(STR_USB_MASS_STORAGE, [] {
    TRACE("USB mass storage");
    setSelectedUsbMode(USB_MASS_STORAGE_MODE);
  });
#if defined(USB_SERIAL_AVAILABLE)
  _usbMenu->addLine(STR_USB_SERIAL, [] {
    TRACE("USB serial");
    setSelectedUsbMode(USB_SERIAL_MODE);
  });
#endif
}

#else

void onUSBConnectMenu(const char *result)
{
  if (result == STR_USB_MASS_STORAGE) {
    setSelectedUsbMode(USB_MASS_STORAGE_MODE);
  } else if (result == STR_USB_JOYSTICK) {
    setSelectedUsbMode(USB_JOYSTICK_MODE);
  }
#if defined(USB_SERIAL_AVAILABLE)
  else if (result == STR_USB_SERIAL) {
    setSelectedUsbMode(USB_SERIAL_MODE);
  }
#endif
  else if (result == STR_EXIT) {
    _usbDisabled = true;
  }
}

void openUsbMenu()
{
  if (popupMenuHandler != onUSBConnectMenu) {
    POPUP_MENU_TITLE(STR_SELECT_MODE);
#if defined(USB_SERIAL_AVAILABLE)
    POPUP_MENU_START(onUSBConnectMenu, 3, STR_USB_JOYSTICK, STR_USB_MASS_STORAGE, STR_USB_SERIAL);
#else
    POPUP_MENU_START(onUSBConnectMenu, 2, STR_USB_JOYSTICK, STR_USB_MASS_STORAGE);
#endif
  }
}

void closeUsbMenu()
{
  CLEAR_POPUP();
}

#endif

#if defined(COLORLCD)
static UsbSDConnected* usbConnectedWindow = nullptr;
#endif

void handleUsbConnection()
{
#if (defined(STM32) || defined(ESP_PLATFORM)) && !defined(SIMU)

  static bool _pluggedUsb = false;
#if defined(ESP_PLATFORM)
  static tmr10ms_t usbStoppedAt = 0;
#endif
  const bool plugged = usbPlugged();
#if defined(ESP_PLATFORM)
  const tmr10ms_t now = get_tmr10ms();
#endif

  if (!plugged) {
    if (_pluggedUsb || usbStarted()) {
      TRACE("USB disconnected, resetting state");
      closeUsbMenu();

      const usbMode previousMode = static_cast<usbMode>(getSelectedUsbMode());
#if defined(COLORLCD)
      const bool hasStorageWindow = (usbConnectedWindow != nullptr);
      if (usbConnectedWindow) {
        usbConnectedWindow->deleteLater();
        usbConnectedWindow = nullptr;
      }
#else
      const bool hasStorageWindow = false;
#endif

      if (usbStarted()) {
        usbStop();
        TRACE("USB stopped");
#if defined(USB_SERIAL_AVAILABLE)
        if (previousMode == USB_SERIAL_MODE) {
          serialStop(SP_VCP);
        }
#endif
      }

      if (previousMode == USB_MASS_STORAGE_MODE || hasStorageWindow) {
        edgeTxResume();
#if !defined(COLORLCD)
        pushEvent(EVT_ENTRY);
#endif
      }

      TRACE("reset selected USB mode");
      setSelectedUsbMode(USB_UNSELECTED_MODE);
      _pluggedUsb = false;
      _usbDisabled = false;
#if defined(USB_CHARGE_CONTROL)
      usbChargerEnableCharge(true);
#endif
#if defined(ESP_PLATFORM)
      // Give USB stack and SD layer a short window before allowing re-start.
      usbStoppedAt = now;
#endif
      return;
    }
  }

  // Note: the unplug transition is fully handled by the (!plugged) block above
  // (which returns), so only the plug transition needs handling here.
  if (!_pluggedUsb && plugged) {
    TRACE("USB plugged");
    _pluggedUsb = true;
    _usbDisabled = false;
#if defined(USB_CHARGE_CONTROL)
    // Apply on plug, not on usbStart(): the mode popup can sit open for a long
    // time and the radio would charge until a mode is picked
    usbChargerEnableCharge(!g_eeGeneral.usbChargeDisabled);
#endif
  }

  #if defined(ESP_PLATFORM)
    if (!_usbDisabled && !usbStarted() && plugged &&
        ((tmr10ms_t)(now - usbStoppedAt) >= 25)) {
  #else
    if (!_usbDisabled && !usbStarted() && plugged) {
  #endif
    if (getSelectedUsbMode() == USB_UNSELECTED_MODE) {
      if (g_eeGeneral.USBMode == USB_UNSELECTED_MODE) {
        openUsbMenu();
      } else {
        setSelectedUsbMode(g_eeGeneral.USBMode);
      }
    }

    // Mode might have been selected in previous block
    // so re-evaluate the condition
    if (getSelectedUsbMode() != USB_UNSELECTED_MODE) {
      const bool isMsc = (getSelectedUsbMode() == USB_MASS_STORAGE_MODE);
      if (isMsc) {
        edgeTxClose(false);
#if defined(COLORLCD)
        if (!usbConnectedWindow) {
          usbConnectedWindow = new UsbSDConnected();
        }
#endif
      }
#if defined(USB_SERIAL_AVAILABLE)
      else if (getSelectedUsbMode() == USB_SERIAL_MODE) {
        serialInit(SP_VCP, serialGetMode(SP_VCP));
      }
#endif

      usbStart();

      if (usbStarted()) {
        TRACE("USB started");
      } else {
        // Start failed (e.g. mass storage with no SD card). usbStart() has
        // already reset the mode to UNSELECTED, so without this guard the next
        // cycle would auto-select and retry every ~250ms forever (and, for
        // mass storage, leave the GUI closed until unplug). Disable USB until
        // the cable is re-plugged (_usbDisabled is cleared on the plug edge),
        // and undo the mass-storage GUI teardown so the radio stays usable.
        TRACE("USB start failed, disabling until re-plug");
        _usbDisabled = true;
        if (isMsc) {
#if defined(COLORLCD)
          if (usbConnectedWindow) {
            usbConnectedWindow->deleteLater();
            usbConnectedWindow = nullptr;
          }
#endif
          edgeTxResume();
#if !defined(COLORLCD)
          pushEvent(EVT_ENTRY);
#endif
        }
      }
    }
  }
#endif  // (defined(STM32) || defined(ESP_PLATFORM)) && !defined(SIMU)
}

void checkSpeakerVolume()
{
#if defined(AUDIO_HP_DETECT_PIN)
  // volume needs to be set on plug/unplug to set the the right volume on each device
  if (hpDetected != audioHeadphoneDetect()) {
    hpDetected = !hpDetected;
    audioSetVolume(currentSpeakerVolume);
  }
#endif
#if defined(AUDIO)
  if (currentSpeakerVolume != requiredSpeakerVolume) {
    currentSpeakerVolume = requiredSpeakerVolume;
#if !defined(SOFTWARE_VOLUME)
    audioSetVolume(currentSpeakerVolume);
#endif
  }
#endif
}

#if defined(USE_HATS_AS_KEYS)
void checkHatsAsKeys()
{
  uint8_t hatsMode = g_model.hatsMode == HATSMODE_GLOBAL ? g_eeGeneral.hatsMode
                                                         : g_model.hatsMode;

  static bool oldHatsModeKeys = hatsMode == HATSMODE_KEYS_ONLY;

  if (hatsMode == HATSMODE_TRIMS_ONLY) {
    setHatsAsKeys(false);
  }

  if (hatsMode == HATSMODE_KEYS_ONLY) {
    setHatsAsKeys(true);
  }

  bool hatsModeKeys = getHatsAsKeys();

  if (hatsModeKeys == oldHatsModeKeys) return;

  oldHatsModeKeys = !oldHatsModeKeys;

  audioKeyPress();
  POPUP_BUBBLE(hatsModeKeys ? STR_HATSMODE_KEYS : STR_HATSMODE_TRIMS, 2000);
}
#endif

#if !defined(COLORLCD)
// Tick count at which to clear our key-lock message. 0 = no message active.
static tmr10ms_t s_keysLockMsgUntil = 0;
static const char* s_keysLockMsg = nullptr;
#endif

void checkKeysLock()
{
  if (consumeKeysLockToggleEvent()) {
    audioKeyPress();
    const char* lockedMsg = STR_KEYS_LOCKED;
#if defined(KEYS_LOCK_KEY1) && defined(KEYS_LOCK_KEY2)
    static char lockedBuf[45];
    const char* k1 = keysGetLabel((EnumKeys)KEYS_LOCK_KEY1);
    const char* k2 = keysGetLabel((EnumKeys)KEYS_LOCK_KEY2);
    snprintf(lockedBuf, sizeof(lockedBuf), STR_KEYS_LOCKED_FMT,
             k1 ? k1 : "?", k2 ? k2 : "?");
    lockedMsg = lockedBuf;
#endif
#if defined(COLORLCD)
    POPUP_BUBBLE(areKeysLocked() ? lockedMsg : STR_KEYS_UNLOCKED, 1500);
#else
    // Can't use a modal POPUP_INFORMATION: keys may be locked, so the user
    // couldn't dismiss it. Keep our own deadline and re-arm POPUP_WAIT every
    // tick below — that survives other code clearing warningText (e.g. the
    // GVAR display in view_main.cpp).
    s_keysLockMsg = areKeysLocked() ? lockedMsg : STR_KEYS_UNLOCKED;
    s_keysLockMsgUntil = get_tmr10ms() + 150;
#endif
  }

#if !defined(COLORLCD)
  if (s_keysLockMsgUntil) {
    if ((int32_t)(get_tmr10ms() - s_keysLockMsgUntil) >= 0) {
      s_keysLockMsgUntil = 0;
      // Only clear if our message is still the active one; another popup
      // may have replaced it in the meantime.
      if (warningText == s_keysLockMsg) CLEAR_POPUP();
      s_keysLockMsg = nullptr;
    } else {
      // Keep the popup fresh every tick — another path (GVAR, etc.) may
      // have cleared warningText; just re-arm it.
      POPUP_WAIT(s_keysLockMsg);
    }
  }
#endif
}

void checkStorageUpdate()
{
#if defined(RTC_BACKUP_RAM) && !defined(SIMU)
  if (TIME_TO_BACKUP_RAM()) {
    if (!UNEXPECTED_SHUTDOWN()) {
      rambackupWrite();
    }
    rambackupDirtyMsk = 0;
  }
#endif
  if (TIME_TO_WRITE()) {
    storageCheck(false);
  }
}

#define BAT_AVG_SAMPLES 8

void checkBatteryAlarms()
{
  // TRACE("checkBatteryAlarms()");
  if (IS_TXBATT_WARNING()) {
    AUDIO_TX_BATTERY_LOW();
    // TRACE("checkBatteryAlarms(): battery low");
  }
}

void checkBattery()
{
  static uint32_t batSum;
  static uint8_t sampleCount;
  // filter battery voltage by averaging it
  if (g_vbat100mV == 0) {
    g_vbat100mV = (getBatteryVoltage() + 5) / 10;
    batSum = 0;
    sampleCount = 0;
  } else {
    batSum += getBatteryVoltage();
    // TRACE("checkBattery(): sampled = %d", getBatteryVoltage());
    if (++sampleCount >= BAT_AVG_SAMPLES) {
      g_vbat100mV = (batSum + BAT_AVG_SAMPLES * 5) / (BAT_AVG_SAMPLES * 10);
      batSum = 0;
      sampleCount = 0;
      // TRACE("checkBattery(): g_vbat100mV = %d", g_vbat100mV);
    }
  }
}

void periodicTick_1s() { checkBattery(); }

void periodicTick_10s()
{
  checkBatteryAlarms();
#if defined(LUA)
  checkLuaMemoryUsage();
#endif
}

void periodicTick()
{
  static uint8_t count10s;
  static uint32_t lastTime;
  if ((get_tmr10ms() - lastTime) >= 100) {
    lastTime += 100;
    periodicTick_1s();
    if (++count10s >= 10) {
      count10s = 0;
      periodicTick_10s();
    }
  }
}

#if defined(GUI) && defined(COLORLCD)
void guiMain(event_t evt)
{
  // On ESP, run LVGL/UI before background Lua. Widget scripts still execute
  // during widget refresh inside LVGL; luaTask() here is mix/SF/GF style work
  // that previously could consume the whole 50ms menus period and skip a frame.
#if defined(ESP_PLATFORM)
#if defined(UI_FRAME_PROFILER)
  uiProfilerEnter(UI_PROF_LVGL);
#endif
  LvglWrapper::instance()->run();
#if defined(UI_FRAME_PROFILER)
  uiProfilerExit(UI_PROF_LVGL);
  uiProfilerEnter(UI_PROF_UI);
#endif
  MainWindow::instance()->run();
#if defined(OPENX1_LUA_FAST_ITER) && defined(LUA)
  // A standalone script's run() is otherwise called once per UI frame, and a
  // frame here is several times longer than a module round trip (a CRSF
  // parameter read is answered in ~5ms): the script would sit idle for the rest
  // of the frame after every request. Give it a few extra turns per frame,
  // spaced far enough apart for the reply to have arrived, so it can talk to
  // the module at its own pace instead of one request per frame.
  // Currently disabled in targets/openx1/esp32_build/CMakeLists.txt: the turns
  // are unconditional, so they cost every script 20ms of sleep and four more
  // run() calls per 33ms frame.
  for (uint8_t i = 0; i < OPENX1_LUA_FAST_ITER; i++) {
    auto luaWin = StandaloneLuaWindow::instance();
    if (!luaWin) break;
    sleep_ms(OPENX1_LUA_FAST_GAP_MS);
    // The script may have closed itself (or started another one) during the
    // previous iteration.
    luaWin = StandaloneLuaWindow::instance();
    if (!luaWin) break;
    luaWin->iterateScript();
  }
#endif
#if defined(UI_FRAME_PROFILER)
  uiProfilerExit(UI_PROF_UI);
#endif
#endif

#if defined(LUA)
  uint32_t t0 = get_tmr10ms();
  uint16_t interval = (lastLuaTime == 0 ? 0 : (t0 - lastLuaTime));
  lastLuaTime = t0;
  if (interval > maxLuaInterval) {
    maxLuaInterval = interval;
  }

  luaDoGc(lsWidgets, false);

  DEBUG_TIMER_START(debugTimerLua);
#if defined(UI_FRAME_PROFILER)
  uiProfilerEnter(UI_PROF_LUA);
#endif
  luaTask(false);
#if defined(UI_FRAME_PROFILER)
  uiProfilerExit(UI_PROF_LUA);
#endif
  DEBUG_TIMER_STOP(debugTimerLua);

  t0 = get_tmr10ms() - t0;
  if (t0 > maxLuaDuration) {
    maxLuaDuration = t0;
  }
#endif

#if !defined(ESP_PLATFORM)
  LvglWrapper::instance()->run();
  MainWindow::instance()->run();
#endif

  bool mainViewRequested = (mainRequestFlags & (1u << REQUEST_MAIN_VIEW));
  if (mainViewRequested) {
    auto viewMain = ViewMain::instance();
    if (g_model.view < viewMain->getMainViewsCount()) {
      viewMain->setCurrentMainView(g_model.view);
      storageDirty(EE_MODEL);
    } else {
      g_model.view = viewMain->getCurrentMainView();
    }
    mainRequestFlags &= ~(1u << REQUEST_MAIN_VIEW);
  }

  bool screenshotRequested = (mainRequestFlags & (1u << REQUEST_SCREENSHOT));
  if (screenshotRequested) {
    writeScreenshot();
    mainRequestFlags &= ~(1u << REQUEST_SCREENSHOT);
  }

#if defined(UI_FRAME_PROFILER)
  uiProfilerFrameEnd();
#endif
}
#elif defined(GUI)

bool handleGui(event_t event)
{
  bool refreshNeeded;
#if defined(LUA)
  bool isTelemView =
      menuHandlers[menuLevel] == menuViewTelemetry &&
      TELEMETRY_SCREEN_TYPE(selectedTelemView) == TELEMETRY_SCREEN_TYPE_SCRIPT;
  bool isStandalone = scriptInternalData[0].reference == SCRIPT_STANDALONE;
  if ((isTelemView || isStandalone) && event) {
    luaPushEvent(event);
  }
  refreshNeeded = luaTask(true);
  if (isTelemView)
    menuHandlers[menuLevel](event);
  else if (scriptInternalData[0].reference != SCRIPT_STANDALONE)
#endif
  // No foreground Lua script is running - clear the screen show normal menu
  {
    lcdClear();
    menuHandlers[menuLevel](event);
    drawStatusLine();
    refreshNeeded = true;
  }
  return refreshNeeded;
}

void guiMain(event_t evt)
{
  bool refreshNeeded = menuEvent || warningText || (popupMenuItemsCount > 0);
#if defined(LUA)
  // TODO better lua stopwatch
  uint32_t t0 = get_tmr10ms();
  uint16_t interval = (lastLuaTime == 0 ? 0 : (t0 - lastLuaTime));
  lastLuaTime = t0;
  if (interval > maxLuaInterval) {
    maxLuaInterval = interval;
  }

  // run Lua scripts that don't use LCD (to use CPU time while LCD DMA is
  // running)
  luaTask(false);

  t0 = get_tmr10ms() - t0;
  if (t0 > maxLuaDuration) {
    maxLuaDuration = t0;
  }
#endif  // #if defined(LUA)

  // wait for LCD DMA to finish before continuing, because code from this point
  // is allowed to change the contents of LCD buffer
  //
  // WARNING: make sure no code above this line does any change to the LCD
  // display buffer!
  //
  lcdRefreshWait();

  if (menuEvent) {
    // we have a popupMenuActive entry or exit event
    if (menuEvent == EVT_ENTRY_UP) {
      menuVerticalPosition = menuVerticalPositions[menuLevel];
      menuVerticalOffset = menuVerticalOffsets[menuLevel];
    } else {
      menuVerticalPosition = 0;
      menuVerticalOffset = 0;
    }

    menuHorizontalPosition = 0;
    evt = menuEvent;
    menuEvent = 0;
  }

  if (isEventCaughtByPopup()) {
    refreshNeeded |= handleGui(0);
  } else {
    refreshNeeded |= handleGui(evt);
    evt = 0;
  }

  if (warningText) {
    // show warning on top of the normal menus
    DISPLAY_WARNING(evt);
  } else if (popupMenuItemsCount > 0) {
    // show popup menu on top of the normal menus
    const char *result = runPopupMenu(evt);
    if (result) {
      TRACE("popupMenuHandler(%s)", result);
      auto handler = popupMenuHandler;
      if (result != STR_UPDATE_LIST) CLEAR_POPUP();
      handler(result);
    }
  }

  if (refreshNeeded) lcdRefresh();

  if (mainRequestFlags & (1u << REQUEST_SCREENSHOT)) {
    writeScreenshot();
    mainRequestFlags &= ~(1u << REQUEST_SCREENSHOT);
  }
}
#endif

// from logs.cpp
void initLoggingTimer();

__attribute__((weak)) void customUIActions() {}

void perMain()
{
  DEBUG_TIMER_START(debugTimerPerMain1);

  checkSpeakerVolume();

  if (!usbPlugged() || (getSelectedUsbMode() == USB_UNSELECTED_MODE)) {
    checkStorageUpdate();
    initLoggingTimer();  // initialize software timer for logging
  }

  handleUsbConnection();

#if defined(SHARED_DSC_HEADPHONE_JACK)
  handleJackConnection();
#endif

  checkTrainerSettings();
  periodicTick();
  DEBUG_TIMER_STOP(debugTimerPerMain1);

  if (mainRequestFlags & (1u << REQUEST_FLIGHT_RESET)) {
    TRACE("Executing requested Flight Reset");
    flightReset();
    mainRequestFlags &= ~(1u << REQUEST_FLIGHT_RESET);
  }

  checkBacklight();

#if defined(USE_HATS_AS_KEYS)
  checkHatsAsKeys();
#endif

  checkKeysLock();


#if defined(RTC_BACKUP_RAM)
  if (UNEXPECTED_SHUTDOWN()) {
#if defined(COLORLCD)
    drawFatalErrorScreen(STR_EMERGENCY_MODE);
#else
    lcdClear();
    menuMainView(0);
    lcdRefresh();
#endif
    return;
  }
#endif

  if ((!usbPlugged() || (getSelectedUsbMode() == USB_UNSELECTED_MODE)) &&
      SD_CARD_PRESENT() && !sdMounted()) {
    sdMount();
  }

  // In case the SD card is removed during the session
  if ((!usbPlugged() || (getSelectedUsbMode() == USB_UNSELECTED_MODE)) &&
      !SD_CARD_PRESENT() && !UNEXPECTED_SHUTDOWN()) {
    // TODO: implement for b/w
#if defined(COLORLCD)
    drawFatalErrorScreen(STR_NO_SDCARD);
    return;
#endif
  }

  if (usbPlugged() && getSelectedUsbMode() == USB_MASS_STORAGE_MODE) {
#if defined(COLORLCD)
    LvglWrapper::instance()->run();
    if (usbConnectedWindow) {
      usbConnectedWindow->checkEvents();
    }
#else
    // disable access to menus
    lcdClear();
    menuMainView(0);
    lcdRefresh();
#endif
    return;
  }

#if defined(MULTIMODULE)
  checkFailsafeMulti();
#endif

#if !defined(COLORLCD)
  event_t evt = getEvent();
#endif

#if defined(KEYS_GPIO_REG_BIND) && defined(BIND_KEY)
  bindButtonHandler(evt);
#endif

#if defined(GUI)
  DEBUG_TIMER_START(debugTimerGuiMain);
#if defined(COLORLCD)

  // Radio specific UI actions
  customUIActions();

  guiMain(0);
  // For color screens show a popup deferred from another task
  show_ui_popup();
  // Show GVAR popup
  if (gvarDisplayTimer > 0) {
    char s[30], *p;
    p = strAppendStringWithIndex(s, STR_GV, gvarLastChanged + 1);
    p = strAppend(p, " ", 1);
    p = strAppend(p, g_model.gvars[gvarLastChanged].name, LEN_GVAR_NAME);
    p = strAppend(p, " = ", 3);
    p = strAppendSigned(p, GVAR_VALUE(gvarLastChanged, getGVarFlightMode(mixerCurrentFlightMode, gvarLastChanged)));
    POPUP_BUBBLE(s, gvarDisplayTimer * 10, 200);
    gvarDisplayTimer = 0;
  }
#else
  guiMain(evt);
#endif
  DEBUG_TIMER_STOP(debugTimerGuiMain);
#endif

#if defined(PCBX9E) && !defined(SIMU)
  toplcdRefreshStart();
  setTopFirstTimer(getValue(MIXSRC_FIRST_TIMER + g_model.toplcdTimer));
  setTopSecondTimer(g_eeGeneral.globalTimer + sessionTimer);
  setTopRssi(TELEMETRY_RSSI());
  setTopBatteryValue(g_vbat100mV);
  setTopBatteryState(GET_TXBATT_BARS(10), IS_TXBATT_WARNING());
  toplcdRefreshEnd();
#endif

#if defined(INTERNAL_GPS)
  gpsWakeup();
#endif
}
