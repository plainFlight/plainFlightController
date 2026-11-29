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

#include "WifiConfig.hpp"
#include "Config.hpp"
#include "InternalConfig.hpp"
#include "Monitor.hpp"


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
* @note     TODO - this can be done better in the hpp.
*/
WifiConfig::WifiConfig(const Settings::Row* const settings, const uint32_t settingsCount, const bool* const loadedDefault, const char* const boardName, float* const batteryVoltage, float* const pitch, float* const roll, float* const yaw)
{
  m_settings = settings;
  m_settingsCount = settingsCount;
  m_loadedDefault = loadedDefault;
  m_boardName = boardName;
  m_batteryVoltage = batteryVoltage;
  m_pitch = pitch;
  m_roll = roll;
  m_yaw = yaw;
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
  server.on(STR_PAGE_MAIN, HTTP_GET, [this](){sendMain();});
  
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
* @brief    Send the main HTML page.
* @note     The page is sent in pieces, so no buffer holds the whole page.
*/
void
WifiConfig::sendMain()
{
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, STR_TEXT_HTML, "");

  sendText(PAGE_HEAD);
  sendText(InternalConfig::SOFTWARE_VERSION);
  sendText(PAGE_BOARD);
  sendText(m_boardName);
  sendText(PAGE_WARNING);
  sendNotice();

  for (uint32_t group = 0U; group < static_cast<uint32_t>(Settings::Group::COUNT); group++)
   {
    sendGroup(static_cast<Settings::Group>(group));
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

  server.sendHeader(STR_LOCATION, STR_ESP_MAIN_URL, true);
  server.send(302, STR_TEXT_PLAIN, "");
}


/**
* @brief    Handle web requests that are not known.
*/
void
WifiConfig::handleNotFound()
{
  Monitor::eventf(MonitorSource::CONFIGURATOR, "handle not found: %s", server.uri().c_str());

  server.sendHeader(STR_LOCATION, STR_ESP_MAIN_URL, true);
  server.send(302, STR_TEXT_PLAIN, "");
}


/**
* @brief    Store the settings sent by one form.
* @note     Only the settings sent are changed. Every value is checked before any is stored, so when one is
*           an unknown key, not a number or out of range, nothing is stored and the reply says why.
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
    sendNotSaved(reason);
    return;
  }

  for (int32_t i = 0; i < argCount; i++)
  {
    if (nullptr == checkArg(i, &shown, reason, sizeof(reason)))
    {
      sendNotSaved(reason);
      return;
    }
  }

  for (int32_t i = 0; i < argCount; i++)
  {
    const Settings::Row* const row = checkArg(i, &shown, reason, sizeof(reason));

    if (nullptr != row->storage.intValue)
    {
      *row->storage.intValue = Settings::toStoredInt(shown, row->scale);
    }
    else
    {
      *row->storage.floatValue = Settings::toStoredFloat(shown, row->scale);
    }
    Monitor::eventf(MonitorSource::CONFIGURATOR, "%s updated: %.*f", row->key, static_cast<int>(row->decimals), shown);
  }

  server.sendHeader(STR_LOCATION, STR_PAGE_MAIN);
  server.send(303);
  m_dataUpdated = true;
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
  const String key = server.argName(index);
  const Settings::Row* row = nullptr;

  for (uint32_t i = 0U; (i < m_settingsCount) && (nullptr == row); i++)
  {
    if (key.equals(m_settings[i].key))
    {
      row = &m_settings[i];
    }
  }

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
* @param    reason  Why it was refused.
*/
void
WifiConfig::sendNotSaved(const char* const reason)
{
  Monitor::eventf(MonitorSource::CONFIGURATOR, "Not saved: %s", reason);

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(400, STR_TEXT_HTML, "");
  sendText(NOT_SAVED_OPEN);
  sendText(reason);
  sendText(NOT_SAVED_CLOSE);
  server.sendContent("", 0U);
}


/**
* @brief    Decode the degrees pers second rates
*/
void
WifiConfig::handleAutoLaunch()
{
  const uint32_t idleUpDuration = static_cast<uint32_t>((server.arg(ARG_AUTO_IDLE_UP_MS).toInt() * 1000));
  const uint32_t throttleUpDuration = static_cast<uint32_t>((server.arg(ARG_AUTO_THROTTLE_MS).toInt() * 1000));
  const uint32_t climbDuration = static_cast<uint32_t>((server.arg(ARG_AUTO_CLIMB_MS).toInt() * 1000));
  const uint32_t climbAngle = static_cast<uint32_t>(server.arg(ARG_AUTO_CLIMB_ANGLE).toInt());
  const uint32_t idleThrottle = static_cast<uint32_t>(server.arg(ARG_AUTO_IDLE_THROTTLE).toInt());
  const uint32_t climbThrottle = static_cast<uint32_t>(server.arg(ARG_AUTO_CLIMB_THROTTLE).toInt());

  Monitor::eventf(MonitorSource::CONFIGURATOR, 
                    "Auto launch updated: :%lu :%lu :%lu :%lu :%lu :%lu", 
                    idleUpDuration, throttleUpDuration, climbDuration, climbAngle, idleThrottle, climbThrottle);

  m_webData->autoLaunch.idleUpDuration = idleUpDuration;
  m_webData->autoLaunch.throttleUpDuration = throttleUpDuration;
  m_webData->autoLaunch.climbDuration = climbDuration;
  m_webData->autoLaunch.climbAngle = climbAngle * 100;
  m_webData->autoLaunch.idleThrottle = idleThrottle;
  m_webData->autoLaunch.climbThrottle = climbThrottle;

  server.sendHeader(STR_LOCATION, STR_PAGE_MAIN);
  server.send(303);
  m_dataUpdated = true;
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
