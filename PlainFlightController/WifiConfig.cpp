/* 
* Copyright (c) 2025, 2026 P.Cook (alias 'plainFlight')
*
* This file is part of the PlainFlightController distribution (https://github.com/plainFlight/plainFlightController).
* 
* This program is free software: you can redistribute it and/or modify  
* it under the terms of the GNU General Public License as published by  
* the Free Software Foundation, version 3.
*
* This program is distributed in the hope that it will be useful, but 
* WITHOUT ANY WARRANTY; without even the implied warranty of 
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU 
* General Public License for more details.
*
* You should have received a copy of the GNU General Public License 
* along with this program. If not, see <http://www.gnu.org/licenses/>.
*/

/**
* @file   WifiConfig.cpp
* @brief  This class contains methods that controls the wifi and HTML web page.
*/

#include <esp_system.h>
#include "WifiConfig.hpp"
#include "Config.hpp"
#include "InternalConfig.hpp"
#include "Monitor.hpp"
#include "Mpu6050.hpp"
#include "Lsm6dsox.hpp"


/**
* @brief    Constructor.
* @param    settings        Table of the settings displayed and updated by the WiFi configurator.
* @param    settingsCount   Number of rows in the table.
* @param    loadedDefault   One flag per row, set when the setting loaded its default at boot.
* @param    boardName       Unique board name, used for the WiFi network name and the page header.
* @param    batteryVoltage  Live battery voltage shown on the page.
* @param    pitch           Live pitch angle shown on the page.
* @param    roll            Live roll angle shown on the page.
* @param    yaw             Live yaw angle shown on the page.
* @param    rcData          Live normalised receiver channels shown on the Status page.
* @note     TODO - this can be done better in the hpp.
*/
WifiConfig::WifiConfig(const Settings::Row* const settings, const uint32_t settingsCount, const bool* const loadedDefault, const char* const boardName, float* const batteryVoltage, float* const pitch, float* const roll, float* const yaw, const RxBase::RxPacket* const rcData)
{
  m_settings = settings;
  m_settingsCount = settingsCount;
  m_loadedDefault = loadedDefault;
  m_boardName = boardName;
  m_batteryVoltage = batteryVoltage;
  m_pitch = pitch;
  m_roll = roll;
  m_yaw = yaw;
  m_rcData = rcData;
}


/**
* @brief    Sets the build identity shown on the Status page, for example a git hash.
* @param    text Build identity. Empty or nullptr leaves the line off the page.
* @note     Nothing in the firmware calls this, so by default the Build line is not shown.
*           A sketch can call it in setup(), for example with a git hash supplied by its build.
*/
void
WifiConfig::setBuildIdentity(const char* const text)
{
  s_buildIdentity = (nullptr != text) ? text : "";
}


/**
* @brief  Wifi state machine enabled by high throttle stick position when disarmed.
*/
void 
WifiConfig::doWiFiStateMachine()
{
  switch (m_state)
  {
    case WifiState::OFF:
      break;

    case WifiState::START:
    {
      Monitor::event(MonitorSource::CONFIGURATOR, "start_wifi");
      const bool ok = startWifiConfigurator();
      m_state = (ok) ? WifiState::SERV_CLIENT : WifiState::OFF;
      break;
    }

    default:
    case WifiState::STOP:
      Monitor::event(MonitorSource::CONFIGURATOR, "stop_wifi");
      stopWifiConfigurator();
      m_state = WifiState::OFF;
      break;
    
    case WifiState::SERV_CLIENT:
    {
      //serviceWifiConfigurator();
      dnsServer.processNextRequest();
      server.handleClient();
      break;  
    } 
  }
}


/**
* @brief  Initiates a wifi access point and server.
* @return True if wifi started.
*/
bool 
WifiConfig::startWifiConfigurator() 
{
  Monitor::event(MonitorSource::CONFIGURATOR, "Configuring access point...");

  IPAddress m_localIP(192,168,4,1);
  IPAddress m_gateway(192,168,4,1);
  IPAddress m_subnet(255,255,255,0);

  WiFi.softAPConfig(m_localIP, m_gateway, m_subnet);

  char ssid[SSID_SIZE] = {0};
  (void)snprintf(ssid, sizeof(ssid), "%s%s", SSID_PREFIX, m_boardName);
  Monitor::eventf(MonitorSource::CONFIGURATOR, "Network name %s", ssid);

  if (!WiFi.softAP(ssid, PASSWORD))
  {
    Monitor::event(MonitorSource::CONFIGURATOR, "Soft AP failed.");
    return false;
  }

  m_localIP = WiFi.softAPIP();
  //Using dns to create a captive portal in an effort to automatically open a webpage.
  dnsServer.start(53, "*", m_localIP);

  //Pages
  server.on(STR_PAGE_ROOT, HTTP_GET, [this](){handleRoot();});
  for (uint32_t i = 0U; i < static_cast<uint32_t>(Page::COUNT); i++)
  {
    const Page page = static_cast<Page>(i);
    server.on(PAGES[i].path, HTTP_GET, [this, page](){sendPage(page);});
  }
  
  //Images&Icons
  server.on(STR_PAGE_FAVICON, HTTP_GET, [this](){server.send(204);});
  
  //Forms
  server.on(STR_FORM_SAVE, HTTP_POST, [this](){handleSave();});

  //Shared files
  server.on(STR_FILE_CSS, HTTP_GET, [this](){sendSharedFile(STR_TEXT_CSS, STYLE_CSS);});
  server.on(STR_FILE_JS, HTTP_GET, [this](){sendSharedFile(STR_TEXT_JS, APP_JS);});

  //Captive portal detection
  server.on(STR_PORTAL_ROOT_1, HTTP_GET, [this](){handleRoot();});
  server.on(STR_PORTAL_ROOT_2, HTTP_GET, [this](){handleRoot();});
  server.on(STR_PORTAL_ROOT_3, HTTP_GET, [this](){handleRoot();});
  server.on(STR_PORTAL_ROOT_4, HTTP_GET, [this](){handleRoot();});
  server.on(STR_PORTAL_ROOT_5, HTTP_GET, [this](){handleRoot();});
  server.onNotFound([this](){handleNotFound();});

  //Handle live updates
  server.on(STR_LIVE_UPDATE_MODEL, HTTP_GET, [this](){handleModelUpdates();});
  server.on(STR_LIVE_UPDATE_STATUS, HTTP_GET, [this](){handleStatusUpdates();});

  server.begin();
  return true;
}


/**
* @brief  Disconnects and turns off wifi.
* @note   Wifi is always off when the model is armed.
*/
void 
WifiConfig::stopWifiConfigurator() 
{
  Monitor::event(MonitorSource::CONFIGURATOR, "Client Disconnected.");
  WiFi.softAPdisconnect();
  WiFi.mode(WIFI_OFF);
  Monitor::event(MonitorSource::CONFIGURATOR, "Wifi stopped");
}


/**
* @brief  Informs caller when new data has been captured.
* @return true when a value has been updated.
*/
bool 
WifiConfig::hasUpdatedData()
{
  const bool updated = m_dataUpdated;
  m_dataUpdated = false;
  return updated;
}


/**
* @brief    Send one page of the configurator.
* @param    page  The page to send.
* @note     The page is sent in pieces, so no buffer holds the whole page.
*/
void
WifiConfig::sendPage(const Page page)
{
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, STR_TEXT_HTML, "");

  sendText(PAGE_HEAD);
  sendText(InternalConfig::SOFTWARE_VERSION);
  sendText(PAGE_BOARD);
  sendText(m_boardName);
  sendNav(page);
  sendText(PAGE_WARNING);
  sendNotice();

  if (Page::STATUS == page)
  {
    sendStatus();
  }
  else
  {
    for (uint32_t group = 0U; group < static_cast<uint32_t>(Settings::Group::COUNT); group++)
    {
      if (page == GROUPS[group].page)
      {
        sendGroup(static_cast<Settings::Group>(group));
      }
    }
  }
  sendText(PAGE_FOOTER);
  server.sendContent("", 0U);    //An empty piece ends the page
}


/**
* @brief    Send one piece of the page.
* @param    text  Text to send.
* @note     Empty text is not sent, as an empty piece would end the page.
*/
void
WifiConfig::sendText(const char* const text)
{
  const size_t length = strlen(text);
 
  if (0U < length)
  {
    server.sendContent(text, length);
  }
}


/**
* @brief    Send the nav bar, with a button for each page.
* @param    page  The page being sent, whose button is highlighted.
*/
void
WifiConfig::sendNav(const Page page)
{
  sendText(NAV_OPEN);

  for (uint32_t i = 0U; i < static_cast<uint32_t>(Page::COUNT); i++)
  {
    char html[NAV_BUFF_SIZE] = {0};
    const char* const current = (static_cast<Page>(i) == page) ? NAV_CURRENT : "";
    const int32_t n = snprintf(html, sizeof(html), NAV_LINK, current, PAGES[i].path, PAGES[i].title);

    if ((n < 0) || (NAV_BUFF_SIZE < static_cast<uint32_t>(n + 1)))
    {
      Monitor::eventf(MonitorSource::CONFIGURATOR, "%s nav button not shown, snprintf buff size error !", PAGES[i].title);
    }
    else
    {
      server.sendContent(html, static_cast<size_t>(n));
    }
  }
}


/**
* @brief    Send the notice listing the settings that loaded their default at boot, if there are any.
*/
void
WifiConfig::sendNotice()
{
  bool anyListed = false;

  for (uint32_t i = 0U; i < m_settingsCount; i++)
  {
    if (m_loadedDefault[i])
    {
      sendText(anyListed ? NOTICE_SEPARATOR : NOTICE_OPEN);
      sendText(m_settings[i].key);
      anyListed = true;
    }
  }

  if (anyListed)
  {
    sendText(NOTICE_CLOSE);
  }
}


/**
* @brief    Send one group of settings as a form with its own Save button.
* @param    group  The group to send.
*/
void
WifiConfig::sendGroup(const Settings::Group group)
{
  const GroupInfo& info = GROUPS[static_cast<uint32_t>(group)];

  sendText(GROUP_OPEN);
  sendText(info.title);
  sendText(GROUP_GRID);
  sendText(info.live);

  for (uint32_t i = 0U; i < m_settingsCount; i++)
  {
    if (group == m_settings[i].group)
    {
      sendRow(m_settings[i]);
    }
  }

  sendText(GROUP_CLOSE);
}


/**
* @brief    Send one setting, with its value, limits and step in the units shown on the page.
* @param    row  The setting.
*/
void
WifiConfig::sendRow(const Settings::Row& row)
{
  char html[ROW_BUFF_SIZE] = {0};
  const int decimals = static_cast<int>(row.decimals);

  const int32_t n = snprintf(html, sizeof(html), ROW,
                             row.label, row.label, row.key,
                             decimals, Settings::toShown(row.storage, row.scale),
                             decimals, row.min,
                             decimals, row.max,
                             decimals, Settings::stepOf(row.decimals),
                             row.label);

  if ((n < 0) || (ROW_BUFF_SIZE < static_cast<uint32_t>(n + 1)))
  {
    Monitor::eventf(MonitorSource::CONFIGURATOR, "%s not shown, snprintf buff size error !", row.key);
  }
  else
  {
    server.sendContent(html, static_cast<size_t>(n));
  }
}


/**
* @brief    Send the fixed values of the Status page, then the places for its live values.
* @note     The build identity line is left out when no build identity was set.
*/
void
WifiConfig::sendStatus()
{
  char gyroRange[16] = {0};
  (void)snprintf(gyroRange, sizeof(gyroRange), "%ld deg/s", static_cast<long>(InternalConfig::gyroRateDegsSecond(Config::GYRO_RATE)));

  sendText(STATUS_OPEN);
  sendStatusRow("Board", m_boardName);
  sendStatusRow("Firmware", InternalConfig::SOFTWARE_VERSION);
  if ('\0' != s_buildIdentity[0])
  {
    sendStatusRow("Build", s_buildIdentity);
  }
  sendStatusRow("Last reset", resetReasonText());
  sendStatusRow("IMU", Config::SelectedImu::NAME);
  sendStatusRow("Gyro range", gyroRange);
  sendText(STATUS_LIVE);
}


/**
* @brief    Send one fixed value of the Status page.
* @param    label  Name of the value.
* @param    value  The value.
*/
void
WifiConfig::sendStatusRow(const char* const label, const char* const value)
{
  char html[STATUS_BUFF_SIZE] = {0};
  const int32_t n = snprintf(html, sizeof(html), STATUS_ROW, label, value);

  if ((n < 0) || (STATUS_BUFF_SIZE < static_cast<uint32_t>(n + 1)))
  {
    Monitor::eventf(MonitorSource::CONFIGURATOR, "%s not shown, snprintf buff size error !", label);
  }
  else
  {
    server.sendContent(html, static_cast<size_t>(n));
  }
}


/**
* @brief    Why the board last started.
* @return   Text for the Status page.
* @note     The reason is recorded at boot and does not change while the board runs. Leaving the
*           configurator restarts the board, so after a configurator session it reads as a software reset.
*/
const char*
WifiConfig::resetReasonText()
{
  switch (esp_reset_reason())
  {
    case ESP_RST_POWERON:   return "Power-on";
    case ESP_RST_EXT:       return "External reset";
    case ESP_RST_SW:        return "Software reset";
    case ESP_RST_PANIC:     return "Crash";
    case ESP_RST_INT_WDT:   return "Interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "Task watchdog";
    case ESP_RST_WDT:       return "Other watchdog";
    case ESP_RST_DEEPSLEEP: return "Wake from deep sleep";
    case ESP_RST_BROWNOUT:  return "Brownout";
    case ESP_RST_SDIO:      return "SDIO reset";
    default:                return "Unknown";
  }
}


/**
* @brief    Send the CSS or JS shared by the page.
* @param    contentType  MIME type of the file.
* @param    content      The file.
* @note     The browser may keep it for an hour, so it is not sent again with each page.
*/
void
WifiConfig::sendSharedFile(const char* const contentType, const char* const content)
{
  server.sendHeader(STR_CACHE_CONTROL, STR_CACHE_ONE_HOUR);
  server.send(200, contentType, content);
}


/**
* @brief    Handle root.
*/
void
WifiConfig::handleRoot()
{
  Monitor::event(MonitorSource::CONFIGURATOR, "handle root");

  server.sendHeader(STR_LOCATION, STR_ESP_TUNING_URL, true);
  server.send(302, STR_TEXT_PLAIN, "");
}


/**
* @brief    Handle web requests that are not known.
*/
void
WifiConfig::handleNotFound()
{
  Monitor::eventf(MonitorSource::CONFIGURATOR, "handle not found: %s", server.uri().c_str());

  server.sendHeader(STR_LOCATION, STR_ESP_TUNING_URL, true);
  server.send(302, STR_TEXT_PLAIN, "");
}


/**
* @brief    Store the settings sent by one form.
* @note     Only the settings sent are changed. Every value is checked before any is stored, so when one is
*           an unknown key, not a number or out of range, nothing is stored and the reply says why.
* @note     Each form sends one group, so the reply goes back to the page of the first setting sent.
*/
void
WifiConfig::handleSave()
{
  const int32_t argCount = server.args();
  char reason[REASON_BUFF_SIZE] = {0};
  float shown = 0.0f;

  if (0 == argCount)
  {
    (void)snprintf(reason, sizeof(reason), "no settings were sent.");
    sendNotSaved(reason, pagePathOf(nullptr));
    return;
  }

  const char* const backPath = pagePathOf(findRow(server.argName(0)));

  for (int32_t i = 0; i < argCount; i++)
  {
    if (nullptr == checkArg(i, &shown, reason, sizeof(reason)))
    {
      sendNotSaved(reason, backPath);
      return;
    }
  }

  for (int32_t i = 0; i < argCount; i++)
  {
    const Settings::Row* const row = checkArg(i, &shown, reason, sizeof(reason));

    if (nullptr != row->storage.uintValue)
    {
      *row->storage.uintValue = Settings::toStoredUint(shown, row->scale);
    }
    else if (nullptr != row->storage.intValue)
    {
      *row->storage.intValue = Settings::toStoredInt(shown, row->scale);
    }
    else
    {
      *row->storage.floatValue = Settings::toStoredFloat(shown, row->scale);
    }
    Monitor::eventf(MonitorSource::CONFIGURATOR, "%s updated: %.*f", row->key, static_cast<int>(row->decimals), shown);
  }

  server.sendHeader(STR_LOCATION, backPath);
  server.send(303);
  m_dataUpdated = true;
}


/**
* @brief    Find a setting by its key.
* @param    key  Key sent by a form.
* @return   The setting, or nullptr when the key is not known.
*/
const Settings::Row*
WifiConfig::findRow(const String& key) const
{
  for (uint32_t i = 0U; i < m_settingsCount; i++)
  {
    if (key.equals(m_settings[i].key))
    {
      return &m_settings[i];
    }
  }
  return nullptr;
}


/**
* @brief    The page that shows a setting.
* @param    row  The setting, or nullptr.
* @return   Path of the page, or of the Tuning page when row is nullptr.
*/
const char*
WifiConfig::pagePathOf(const Settings::Row* const row) const
{
  const Page page = (nullptr != row) ? GROUPS[static_cast<uint32_t>(row->group)].page : Page::TUNING;
  return PAGES[static_cast<uint32_t>(page)].path;
}


/**
* @brief    Check one value sent by a form.
* @param    index       Index of the value among those sent.
* @param    shown       Receives the value, in the units shown on the page, when it is valid.
* @param    reason      Receives why the value is not valid.
* @param    reasonSize  Size of the reason buffer.
* @return   The setting the value is for, or nullptr when the value is not valid.
* @note     The reason does not repeat the text sent, so the reply cannot carry markup from the request.
*/
const Settings::Row*
WifiConfig::checkArg(const int32_t index, float* const shown, char* const reason, const size_t reasonSize)
{
  const Settings::Row* const row = findRow(server.argName(index));

  if (nullptr == row)
  {
    (void)snprintf(reason, reasonSize, "a setting sent is not known.");
    return nullptr;
  }

  if (!Settings::parseValue(server.arg(index).c_str(), shown))
  {
    (void)snprintf(reason, reasonSize, "%s is not a number.", row->key);
    return nullptr;
  }

  if (!Settings::isInRange(*shown, row->min, row->max))
  {
    const int decimals = static_cast<int>(row->decimals);
    (void)snprintf(reason, reasonSize, "%s = %g is outside %.*f to %.*f.", row->key, static_cast<double>(*shown), decimals, row->min, decimals, row->max);
    return nullptr;
  }

  return row;
}


/**
* @brief    Reply to a save that was refused.
* @param    reason    Why it was refused.
* @param    backPath  Path of the page the reply links back to.
*/
void
WifiConfig::sendNotSaved(const char* const reason, const char* const backPath)
{
  Monitor::eventf(MonitorSource::CONFIGURATOR, "Not saved: %s", reason);

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(400, STR_TEXT_HTML, "");
  sendText(NOT_SAVED_OPEN);
  sendText(reason);
  sendText(NOT_SAVED_LINK);
  sendText(backPath);
  sendText(NOT_SAVED_CLOSE);
  server.sendContent("", 0U);
}


/**
* @brief    Process and send live updates.
*/
void
WifiConfig::handleModelUpdates()
{
  constexpr uint8_t BUFF_SIZE = 96U;
  char json[BUFF_SIZE] = {0};

  const int32_t n = snprintf(
            json, sizeof(json),
            "{\"pitch\":%.1f,\"roll\":%.1f,\"yaw\":%.1f,\"volts\":%.2f}",
            *m_pitch, *m_roll, *m_yaw, *m_batteryVoltage);

  Monitor::eventf(MonitorSource::CONFIGURATOR, "Model update: %s", json);

  if (BUFF_SIZE < (n+1))
  {
    Serial.println("snprintf buff size error !");
  }
  else
  {
    server.send(200, STR_APP_JSON, json);
  }
}


/**
* @brief    Send the live values of the Status page.
* @note     Not logged, as the page asks about 10 times a second.
*/
void
WifiConfig::handleStatusUpdates()
{
  constexpr uint32_t BUFF_SIZE = 256U;
  char json[BUFF_SIZE] = {0};

  int32_t n = snprintf(json, sizeof(json), "{\"heap\":%lu,\"volts\":%.2f,\"rc\":[",
                       static_cast<unsigned long>(ESP.getFreeHeap()), *m_batteryVoltage);

  for (uint32_t ch = 0U; (ch < RxBase::MAX_RX_CHANNELS) && (0 <= n) && (static_cast<uint32_t>(n) < BUFF_SIZE); ch++)
  {
    n += snprintf(&json[n], sizeof(json) - static_cast<size_t>(n), (0U == ch) ? "%ld" : ",%ld", static_cast<long>(m_rcData->ch[ch]));
  }

  if ((0 <= n) && (static_cast<uint32_t>(n) < BUFF_SIZE))
  {
    n += snprintf(&json[n], sizeof(json) - static_cast<size_t>(n), "]}");
  }

  if ((n < 0) || (BUFF_SIZE < static_cast<uint32_t>(n + 1)))
  {
    Monitor::event(MonitorSource::CONFIGURATOR, "Status data not sent, snprintf buff size error !");
    server.send(500);
  }
  else
  {
    server.send(200, STR_APP_JSON, json);
  }
}
