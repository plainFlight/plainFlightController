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
#include "Mpu6050.hpp"
#include "Lsm6dsox.hpp"
#include <lwip/sockets.h>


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
* @param    calibrateEsc    ESC calibration request, shown and changed on the Calibration page.
* @note     TODO - this can be done better in the hpp.
*/
WifiConfig::WifiConfig(const Settings::Row* const settings, const uint32_t settingsCount, const bool* const loadedDefault, const char* const boardName, float* const batteryVoltage, float* const pitch, float* const roll, float* const yaw, const RxBase::RxPacket* const rcData, bool* const calibrateEsc)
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
  m_calibrateEsc = calibrateEsc;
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
      m_liveDataMs.store(millis());    //loop() has just updated the live values, see liveDataIsFresh()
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

  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = HTTP_PORT;
  config.core_id = HTTPD_CORE;
  config.stack_size = HTTPD_STACK_SIZE;
  config.max_open_sockets = HTTPD_MAX_SOCKETS;
  config.max_uri_handlers = HTTPD_MAX_URI_HANDLERS;
  config.lru_purge_enable = true;    //When full, close the connection idle longest
  config.open_fn = onSocketOpen;

  if (ESP_OK != httpd_start(&m_httpd, &config))
  {
    Monitor::event(MonitorSource::CONFIGURATOR, "Web server failed to start.");
    m_httpd = nullptr;
    return false;
  }

  //Pages
  registerUri(STR_PAGE_ROOT, HTTP_GET, handleRoot, nullptr);
  for (uint32_t i = 0U; i < static_cast<uint32_t>(Page::COUNT); i++)
  {
    m_pageRoutes[i] = {this, static_cast<Page>(i)};
    registerUri(PAGES[i].path, HTTP_GET, handlePage, &m_pageRoutes[i]);
  }
  
  //Images&Icons
  registerUri(STR_PAGE_FAVICON, HTTP_GET, handleFavicon, nullptr);
  
  //Forms
  registerUri(STR_FORM_SAVE, HTTP_POST, handleSave, this);
  registerUri(STR_FORM_ESC, HTTP_POST, handleEscCalibration, this);

  //Shared files
  registerUri(STR_FILE_CSS, HTTP_GET, handleCss, nullptr);
  registerUri(STR_FILE_JS, HTTP_GET, handleJs, nullptr);

  //Captive portal detection
  for (const char* const path : PORTAL_ROOTS)
  {
    registerUri(path, HTTP_GET, handleRoot, nullptr);
  }
  (void)httpd_register_err_handler(m_httpd, HTTPD_404_NOT_FOUND, handleNotFound);

  //Handle live updates
  registerUri(STR_LIVE_UPDATE_MODEL, HTTP_GET, handleModelUpdates, this);
  registerUri(STR_LIVE_UPDATE_STATUS, HTTP_GET, handleStatusUpdates, this);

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
  if (nullptr != m_httpd)
  {
    (void)httpd_stop(m_httpd);
    m_httpd = nullptr;
  }
  WiFi.softAPdisconnect();
  WiFi.mode(WIFI_OFF);
  Monitor::event(MonitorSource::CONFIGURATOR, "Wifi stopped");
}


/**
* @brief  Stores the values of a form saved on the web page, if one is waiting.
* @return true when values have been stored, so the settings file needs writing.
* @note   Called from loop(), so a form's values all change between two loops and never while a loop uses them.
*/
bool 
WifiConfig::hasUpdatedData()
{
  SaveState expected = SaveState::PENDING;

  if (!m_saveState.compare_exchange_strong(expected, SaveState::APPLYING))
  {
    return false;
  }

  if (m_escForm)
  {
    *m_calibrateEsc = m_escRequest;
    Monitor::event(MonitorSource::CONFIGURATOR, m_escRequest ? "ESC calibration requested for next power-up" : "ESC calibration request cancelled");
  }
  else
  {
    applySave();
  }
  m_saveState.store(SaveState::IDLE);
  return true;
}


/**
* @brief  Store each value of the saved form in m_saveBody.
* @note   saveForm() has checked every value, so none is refused here.
*/
void
WifiConfig::applySave()
{
  const char* key = m_saveBody;

  for (uint32_t i = 0U; i < m_savePairs; i++)
  {
    const char* const value = key + strlen(key) + 1U;
    char reason[REASON_BUFF_SIZE] = {0};
    float shown = 0.0f;
    const Settings::Row* const row = checkArg(key, value, &shown, reason, sizeof(reason));

    if (nullptr != row)
    {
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
    key = value + strlen(value) + 1U;
  }
}


/**
* @brief    Ask the web server to answer requests for one path.
* @param    path     Path of the request.
* @param    method   HTTP_GET or HTTP_POST.
* @param    handler  Answers the request, in the web server's task.
* @param    context  Given to the handler as req->user_ctx.
*/
void
WifiConfig::registerUri(const char* const path, const httpd_method_t method, esp_err_t (*const handler)(httpd_req_t* r), void* const context)
{
  httpd_uri_t uri = {};
  uri.uri = path;
  uri.method = method;
  uri.handler = handler;
  uri.user_ctx = context;

  if (ESP_OK != httpd_register_uri_handler(m_httpd, &uri))
  {
    Monitor::eventf(MonitorSource::CONFIGURATOR, "%s not served, httpd_register_uri_handler failed !", path);
  }
}


/**
* @brief    Turn off Nagle's algorithm on each new connection.
* @param    hd      The server (not used).
* @param    sockfd  The new connection's socket.
* @return   ESP_OK, so the connection is kept.
* @note     esp_http_server writes a reply's headers and body separately. With Nagle on, each later write waits for
*           the client to acknowledge the one before, and clients delay that on a connection that stays open.
*/
esp_err_t
WifiConfig::onSocketOpen(httpd_handle_t /*hd*/, int sockfd)
{
  const int noDelay = 1;
  (void)setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof(noDelay));
  return ESP_OK;
}


/**
* @brief    Answer a request for one of the pages in Html::PAGES.
* @param    req  The request. user_ctx holds the page's PageRoute.
* @return   ESP_OK when the page was sent.
*/
esp_err_t
WifiConfig::handlePage(httpd_req_t* const req)
{
  const PageRoute* const route = static_cast<const PageRoute*>(req->user_ctx);
  return route->self->sendPage(req, route->page);
}


/**
* @brief    Send one page of the configurator.
* @param    req   The request being answered.
* @param    page  The page to send.
* @return   ESP_OK when the page was sent.
* @note     The page is sent in pieces, so no buffer holds the whole page.
* @note     Runs in the web server's task, which answers one request at a time, so m_req is not shared.
*/
esp_err_t
WifiConfig::sendPage(httpd_req_t* const req, const Page page)
{
  m_req = req;
  m_sendResult = ESP_OK;
  (void)httpd_resp_set_type(req, STR_TEXT_HTML);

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
    if (Page::CALIBRATION == page)
    {
      sendText(*m_calibrateEsc ? ESC_PENDING : ESC_REQUEST);
    }
  }
  sendText(PAGE_FOOTER);
  sendChunk(nullptr, 0U);    //An empty piece ends the page
  return m_sendResult;
}


/**
* @brief    Add one piece to the reply to m_req.
* @param    text    Text to send.
* @param    length  Length of text. Zero ends the reply.
* @note     Pieces are gathered in m_chunkBuff and sent when it is full or the reply ends. Each send is a chunk with
*           its own size line, and Nagle's algorithm is off, so sending every piece as it comes would put a few
*           dozen small packets on the air for each page.
*/
void
WifiConfig::sendChunk(const char* const text, const size_t length)
{
  const bool ending = (0U == length);

  if ((0U < m_chunkLength) && (ending || (sizeof(m_chunkBuff) < (m_chunkLength + length))))
  {
    sendPiece(m_chunkBuff, m_chunkLength);
    m_chunkLength = 0U;
  }

  if (ending || (sizeof(m_chunkBuff) < length))
  {
    sendPiece(text, length);
  }
  else
  {
    (void)memcpy(&m_chunkBuff[m_chunkLength], text, length);
    m_chunkLength += length;
  }
}


/**
* @brief    Send one chunk of the reply to m_req.
* @param    text    Text to send.
* @param    length  Length of text. Zero ends the reply.
* @note     Once a chunk fails, for example because the browser has gone, the rest are not sent.
*/
void
WifiConfig::sendPiece(const char* const text, const size_t length)
{
  if (ESP_OK == m_sendResult)
  {
    m_sendResult = httpd_resp_send_chunk(m_req, text, static_cast<ssize_t>(length));
  }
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
    sendChunk(text, length);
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
      sendChunk(html, static_cast<size_t>(n));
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
    sendChunk(html, static_cast<size_t>(n));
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
    sendChunk(html, static_cast<size_t>(n));
  }
}


/**
* @brief    Answer a request for the favicon, which there is none of.
* @param    req  The request.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::handleFavicon(httpd_req_t* const req)
{
  (void)httpd_resp_set_status(req, STR_HTTP_204);
  return httpd_resp_send(req, nullptr, 0);
}


/**
* @brief    Answer a request for the CSS shared by the pages.
* @param    req  The request.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::handleCss(httpd_req_t* const req)
{
  return sendSharedFile(req, STR_TEXT_CSS, STYLE_CSS);
}


/**
* @brief    Answer a request for the JS shared by the pages.
* @param    req  The request.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::handleJs(httpd_req_t* const req)
{
  return sendSharedFile(req, STR_TEXT_JS, APP_JS);
}


/**
* @brief    Send the CSS or JS shared by the page.
* @param    req          The request being answered.
* @param    contentType  MIME type of the file.
* @param    content      The file.
* @return   ESP_OK when the reply was sent.
* @note     The browser may keep it for an hour, so it is not sent again with each page.
*/
esp_err_t
WifiConfig::sendSharedFile(httpd_req_t* const req, const char* const contentType, const char* const content)
{
  (void)httpd_resp_set_hdr(req, STR_CACHE_CONTROL, STR_CACHE_ONE_HOUR);
  (void)httpd_resp_set_type(req, contentType);
  return httpd_resp_send(req, content, HTTPD_RESP_USE_STRLEN);
}


/**
* @brief    Handle root, and the captive portal detection paths.
* @param    req  The request.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::handleRoot(httpd_req_t* const req)
{
  Monitor::event(MonitorSource::CONFIGURATOR, "handle root");
  return sendRedirect(req);
}


/**
* @brief    Handle web requests that are not known.
* @param    req    The request.
* @param    error  Always HTTPD_404_NOT_FOUND, the only error this is registered for.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::handleNotFound(httpd_req_t* const req, httpd_err_code_t /*error*/)
{
  Monitor::eventf(MonitorSource::CONFIGURATOR, "handle not found: %s", req->uri);
  return sendRedirect(req);
}


/**
* @brief    Send the browser to the Tuning page.
* @param    req  The request being answered.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::sendRedirect(httpd_req_t* const req)
{
  (void)httpd_resp_set_status(req, STR_HTTP_302);
  (void)httpd_resp_set_hdr(req, STR_LOCATION, STR_ESP_TUNING_URL);
  (void)httpd_resp_set_type(req, STR_TEXT_PLAIN);
  return httpd_resp_send(req, nullptr, 0);
}


/**
* @brief    Answer a form saved on the web page.
* @param    req  The request. user_ctx holds the WifiConfig.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::handleSave(httpd_req_t* const req)
{
  WifiConfig* const self = static_cast<WifiConfig*>(req->user_ctx);
  return self->saveForm(req);
}


/**
* @brief    Check a saved form and have loop() store its values.
* @param    req  The request being answered.
* @return   ESP_OK when the reply was sent.
* @note     Nothing is stored unless every value sent is valid. The reply sends the browser back to the page
*           of the first setting sent, or explains why nothing was saved.
* @note     Runs in the web server's task, which answers one request at a time.
*/
esp_err_t
WifiConfig::saveForm(httpd_req_t* const req)
{
  const size_t length = req->content_len;

  if (0U == length)
  {
    return sendNotSaved(req, "no settings were sent.", pagePathOf(nullptr));
  }

  if (sizeof(m_saveBody) <= length)
  {
    return sendNotSaved(req, "too much was sent.", pagePathOf(nullptr));    //The web server discards what was not read
  }

  if (!receiveForm(req, length))
  {
    return ESP_FAIL;    //The browser has gone or stopped sending, so the web server closes the connection
  }

  const uint32_t pairs = splitForm(length);
  const char* const backPath = pagePathOf(findRow(m_saveBody));    //The first key starts the buffer

  if (0U == pairs)
  {
    return sendNotSaved(req, "a setting sent is not known.", backPath);
  }

  const char* key = m_saveBody;
  for (uint32_t i = 0U; i < pairs; i++)
  {
    const char* const value = key + strlen(key) + 1U;
    char reason[REASON_BUFF_SIZE] = {0};
    float shown = 0.0f;

    if (nullptr == checkArg(key, value, &shown, reason, sizeof(reason)))
    {
      return sendNotSaved(req, reason, backPath);
    }
    key = value + strlen(value) + 1U;
  }

  m_savePairs = pairs;
  m_escForm = false;
  if (!handOverSave())
  {
    return sendNotSaved(req, "the flight controller is not in the configurator, check the arm switch is off.", backPath);
  }

  (void)httpd_resp_set_status(req, STR_HTTP_303);
  (void)httpd_resp_set_hdr(req, STR_LOCATION, backPath);
  return httpd_resp_send(req, nullptr, 0);
}


/**
* @brief    Answer the ESC calibration form on the Calibration page.
* @param    req  The request. user_ctx holds the WifiConfig.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::handleEscCalibration(httpd_req_t* const req)
{
  WifiConfig* const self = static_cast<WifiConfig*>(req->user_ctx);
  return self->escForm(req);
}


/**
* @brief    Request or cancel ESC calibration at the next power-up, and have loop() store it.
* @param    req  The request being answered.
* @return   ESP_OK when the reply was sent.
* @note     A request must confirm the propellers are removed. Any other value of "calibrate" cancels.
* @note     Runs in the web server's task, which answers one request at a time.
*/
esp_err_t
WifiConfig::escForm(httpd_req_t* const req)
{
  const char* const backPath = PAGES[static_cast<uint32_t>(Page::CALIBRATION)].path;
  const size_t length = req->content_len;

  if ((0U == length) || (sizeof(m_saveBody) <= length))
  {
    return sendNotSaved(req, "the request was not understood.", backPath);
  }

  if (!receiveForm(req, length))
  {
    return ESP_FAIL;    //The browser has gone or stopped sending, so the web server closes the connection
  }

  bool request = false;
  bool propsRemoved = false;
  const uint32_t pairs = splitForm(length);
  const char* key = m_saveBody;

  for (uint32_t i = 0U; i < pairs; i++)
  {
    const char* const value = key + strlen(key) + 1U;

    if (0 == strcmp(key, "calibrate"))
    {
      request = (0 == strcmp(value, "1"));
    }
    else if (0 == strcmp(key, "props"))
    {
      propsRemoved = (0 == strcmp(value, "on"));
    }
    key = value + strlen(value) + 1U;
  }

  if (request && !propsRemoved)
  {
    return sendNotSaved(req, "propellers were not confirmed removed.", backPath);
  }

  m_escForm = true;
  m_escRequest = request;
  if (!handOverSave())
  {
    return sendNotSaved(req, "the flight controller is not in the configurator, check the arm switch is off.", backPath);
  }

  (void)httpd_resp_set_status(req, STR_HTTP_303);
  (void)httpd_resp_set_hdr(req, STR_LOCATION, backPath);
  return httpd_resp_send(req, nullptr, 0);
}


/**
* @brief    Read the body of a saved form into m_saveBody.
* @param    req     The request being answered.
* @param    length  Length of the body, less than the size of m_saveBody.
* @return   True when the whole body was read.
* @note     A body can arrive in more than one piece, so reading goes on until all of it is in.
*/
bool
WifiConfig::receiveForm(httpd_req_t* const req, const size_t length)
{
  size_t received = 0U;

  while (received < length)
  {
    const int n = httpd_req_recv(req, &m_saveBody[received], length - received);

    if (n <= 0)
    {
      return false;   //Timed out, or the connection closed
    }
    received += static_cast<size_t>(n);
  }
  return true;
}


/**
* @brief    Split the form in m_saveBody into keys and values, and decode them.
* @param    length  Length of the form, less than the size of m_saveBody.
* @return   Number of keys, or 0 when a part of the form has no '='.
* @note     A form is sent as key=value&key=value, with a space sent as '+' and other characters as %xx.
*           Each '&' and the first '=' of each part become terminators, so the buffer then holds key, value,
*           key, value... as strings one after another. Decoding only ever shortens the text, so it is done in place.
* @note     %00 is left as it is, so an encoded terminator cannot cut a key or value short.
*/
uint32_t
WifiConfig::splitForm(const size_t length)
{
  uint32_t pairs = 0U;
  bool hasValue = false;
  size_t out = 0U;

  for (size_t in = 0U; in <= length; in++)
  {
    const char c = (in < length) ? m_saveBody[in] : '&';    //The end closes the last part

    if ('&' == c)
    {
      m_saveBody[out++] = '\0';
      if (!hasValue)
      {
        return 0U;
      }
      pairs++;
      hasValue = false;
    }
    else if (('=' == c) && !hasValue)
    {
      m_saveBody[out++] = '\0';
      hasValue = true;
    }
    else if ('+' == c)
    {
      m_saveBody[out++] = ' ';
    }
    else if (('%' == c) && ((in + 2U) < length) && (0 < hexByte(&m_saveBody[in + 1U])))
    {
      m_saveBody[out++] = static_cast<char>(hexByte(&m_saveBody[in + 1U]));
      in += 2U;
    }
    else
    {
      m_saveBody[out++] = c;
    }
  }
  return pairs;
}


/**
* @brief    The value of two hexadecimal digits, as sent after a % in a form.
* @param    text  The two digits, upper or lower case.
* @return   0 to 255, or -1 when either character is not a hexadecimal digit.
*/
int32_t
WifiConfig::hexByte(const char* const text)
{
  int32_t value = 0;

  for (uint32_t i = 0U; (i < 2U) && (0 <= value); i++)
  {
    const char c = text[i];

    if (('0' <= c) && (c <= '9'))
    {
      value = (value * 16) + (c - '0');
    }
    else if (('A' <= c) && (c <= 'F'))
    {
      value = (value * 16) + (c - 'A') + 10;
    }
    else if (('a' <= c) && (c <= 'f'))
    {
      value = (value * 16) + (c - 'a') + 10;
    }
    else
    {
      value = -1;
    }
  }
  return value;
}


/**
* @brief    Hand the checked form in m_saveBody to loop(), and wait until loop() has stored its values.
* @return   True when the values were stored. False when loop() did not take the form within SAVE_WAIT_MS, for
*           example while the arm switch is on, as Configurator::operate() then does not run. The form is then withdrawn.
* @note     m_saveState says who may use m_saveBody: this task when IDLE, loop() once it has made it APPLYING.
*           Whichever side moves it away from PENDING first wins, so a form is never both stored and withdrawn.
* @note     Waiting means the page the reply sends the browser to already shows the new values.
*/
bool
WifiConfig::handOverSave()
{
  m_saveState.store(SaveState::PENDING);

  const uint32_t start = millis();
  while ((SaveState::PENDING == m_saveState.load()) && ((millis() - start) < SAVE_WAIT_MS))
  {
    vTaskDelay(1);
  }

  SaveState expected = SaveState::PENDING;
  if (m_saveState.compare_exchange_strong(expected, SaveState::IDLE))
  {
    return false;
  }

  while (SaveState::IDLE != m_saveState.load())
  {
    vTaskDelay(1);    //loop() is storing the values, which takes far less than a tick
  }
  return true;
}


/**
* @brief    Find a setting by its key.
* @param    key  Key sent by a form.
* @return   The setting, or nullptr when the key is not known.
*/
const Settings::Row*
WifiConfig::findRow(const char* const key) const
{
  for (uint32_t i = 0U; i < m_settingsCount; i++)
  {
    if (0 == strcmp(key, m_settings[i].key))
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
* @param    key         Key sent.
* @param    value       Value sent.
* @param    shown       Receives the value, in the units shown on the page, when it is valid.
* @param    reason      Receives why the value is not valid.
* @param    reasonSize  Size of the reason buffer.
* @return   The setting the value is for, or nullptr when the value is not valid.
* @note     The reason does not repeat the text sent, so the reply cannot carry markup from the request.
*/
const Settings::Row*
WifiConfig::checkArg(const char* const key, const char* const value, float* const shown, char* const reason, const size_t reasonSize) const
{
  const Settings::Row* const row = findRow(key);

  if (nullptr == row)
  {
    (void)snprintf(reason, reasonSize, "a setting sent is not known.");
    return nullptr;
  }

  if (!Settings::parseValue(value, shown))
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
* @param    req       The request being answered.
* @param    reason    Why it was refused.
* @param    backPath  Path of the page the reply links back to.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::sendNotSaved(httpd_req_t* const req, const char* const reason, const char* const backPath)
{
  Monitor::eventf(MonitorSource::CONFIGURATOR, "Not saved: %s", reason);

  m_req = req;
  m_sendResult = ESP_OK;
  (void)httpd_resp_set_status(req, STR_HTTP_400);
  (void)httpd_resp_set_type(req, STR_TEXT_HTML);
  sendText(NOT_SAVED_OPEN);
  sendText(reason);
  sendText(NOT_SAVED_LINK);
  sendText(backPath);
  sendText(NOT_SAVED_CLOSE);
  sendChunk(nullptr, 0U);
  return m_sendResult;
}


/**
* @brief    Process and send live updates.
* @param    req  The request. user_ctx holds the WifiConfig.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::handleModelUpdates(httpd_req_t* const req)
{
  const WifiConfig* const self = static_cast<const WifiConfig*>(req->user_ctx);

  if (!self->liveDataIsFresh())
  {
    return sendNoLiveData(req);
  }
  
  constexpr uint8_t BUFF_SIZE = 96U;
  char json[BUFF_SIZE] = {0};

  const int32_t n = snprintf(
            json, sizeof(json),
            "{\"pitch\":%.1f,\"roll\":%.1f,\"yaw\":%.1f,\"volts\":%.2f}",
            *self->m_pitch, *self->m_roll, *self->m_yaw, *self->m_batteryVoltage);

  Monitor::eventf(MonitorSource::CONFIGURATOR, "Model update: %s", json);

  if (BUFF_SIZE < (n+1))
  {
    Serial.println("snprintf buff size error !");
    return httpd_resp_send_500(req);
  }
  else
  {
    (void)httpd_resp_set_type(req, STR_APP_JSON);
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
  }
}


/**
* @brief    Send the live values of the Status page.
* @param    req  The request. user_ctx holds the WifiConfig.
* @return   ESP_OK when the reply was sent.
* @note     Not logged, as the page asks about 10 times a second.
*/
esp_err_t
WifiConfig::handleStatusUpdates(httpd_req_t* const req)
{
  const WifiConfig* const self = static_cast<const WifiConfig*>(req->user_ctx);
  char json[STATUS_JSON_SIZE] = {0};

  if (!self->liveDataIsFresh())
  {
    return sendNoLiveData(req);
  }

  if (!self->buildStatusJson(json, sizeof(json)))
  {
    Monitor::event(MonitorSource::CONFIGURATOR, "Status data not sent, snprintf buff size error !");
    return httpd_resp_send_500(req);
  }
  else
  {
    (void)httpd_resp_set_type(req, STR_APP_JSON);
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
  }
}


/**
* @brief    Write the live values of the Status page as JSON.
* @param    json  Receives the text.
* @param    size  Size of json.
* @return   True when the whole text fitted.
*/
bool
WifiConfig::buildStatusJson(char* const json, const uint32_t size) const
{
  int32_t n = snprintf(json, size, "{\"heap\":%lu,\"volts\":%.2f,\"rc\":[",
                       static_cast<unsigned long>(ESP.getFreeHeap()), *m_batteryVoltage);

  for (uint32_t ch = 0U; (ch < RxBase::MAX_RX_CHANNELS) && (0 <= n) && (static_cast<uint32_t>(n) < size); ch++)
  {
    n += snprintf(&json[n], size - static_cast<size_t>(n), (0U == ch) ? "%ld" : ",%ld", static_cast<long>(m_rcData->ch[ch]));
  }

  if ((0 <= n) && (static_cast<uint32_t>(n) < size))
  {
    n += snprintf(&json[n], size - static_cast<size_t>(n), "]}");
  }

  return (0 <= n) && (static_cast<uint32_t>(n) < size);
}


/**
* @brief    Whether loop() has updated the live values recently.
* @return   True when the last update is less than LIVE_DATA_MAX_AGE_MS old.
* @note     loop() stops updating them when it leaves the configurator, for example while the arm switch is on.
*/
bool
WifiConfig::liveDataIsFresh() const
{
  return (millis() - m_liveDataMs.load()) < LIVE_DATA_MAX_AGE_MS;
}


/**
* @brief    Reply that there are no live values, so the page shows its "No live data" notice.
* @param    req  The request.
* @return   ESP_OK when the reply was sent.
*/
esp_err_t
WifiConfig::sendNoLiveData(httpd_req_t* const req)
{
  (void)httpd_resp_set_status(req, STR_HTTP_503);
  (void)httpd_resp_set_type(req, STR_TEXT_PLAIN);
  return httpd_resp_send(req, "No live data", HTTPD_RESP_USE_STRLEN);
}
