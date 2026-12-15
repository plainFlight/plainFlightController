/* 
* Copyright (c) 2025 P.Cook (alias 'plainFlight')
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
* @file   WifiConfig.hpp
* @brief  This class contains methods that controls the wifi and HTML web page.
*/

#pragma once

#include <atomic>
#include <WiFi.h>
#include <DNSServer.h>
#include <esp_http_server.h>
#include "Html.hpp"
#include "Settings.hpp"
#include "RxBase.hpp"
#include "Config.hpp"



/**
* @class  WifiConfig
* @note   Inherits Html class.
*/
class WifiConfig : public Html
{
  public:
    WifiConfig(const Settings::Row* const settings, const uint32_t settingsCount, const bool* const loadedDefault, const char* const boardName, float* const batteryVoltage, float* const pitch, float* const roll, float* const yaw, const RxBase::RxPacket* const rcData, bool* const calibrateEsc);
    static void setBuildIdentity(const char* const text);
    void doWiFiStateMachine();
    bool startWifiConfigurator();
    void stopWifiConfigurator();
    void serviceWifiConfigurator();
    bool hasUpdatedData();

  private:

    enum class WifiState : uint32_t
    {
      OFF = 0U,
      START,
      STOP,
      SERV_CLIENT
    };

    /**
    * @brief  Where a saved form is between the web server's task and loop(), see handOverSave().
    */
    enum class SaveState : uint32_t
    {
      IDLE = 0U,    //No form waiting
      PENDING,      //A checked form is waiting in m_saveBody for loop()
      APPLYING      //loop() is storing its values
    };

    // Set these to your desired credentials. The network name is SSID_PREFIX followed by the board name.
    static constexpr char SSID_PREFIX[] = "PlainFlight-";
    static constexpr uint32_t SSID_SIZE = 33U;    //32 characters at most, and the terminator
    static constexpr char PASSWORD[] = "12345678";
    static constexpr uint32_t ROW_BUFF_SIZE = 700U;      //One setting on the web page, see Html::ROW
    static constexpr uint32_t REASON_BUFF_SIZE = 96U;    //Why a save was refused
    static constexpr uint32_t NAV_BUFF_SIZE = 96U;       //One nav bar button, see Html::NAV_LINK
    static constexpr uint32_t STATUS_BUFF_SIZE = 160U;   //One fixed value on the Status page, see Html::STATUS_ROW
    static constexpr uint32_t STATUS_JSON_SIZE = 256U;   //Live values of the Status page
    static constexpr uint32_t CHUNK_BUFF_SIZE = 2048U;   //Pieces of a page gathered before each send, see sendChunk()
    static constexpr uint32_t SAVE_BODY_SIZE = 256U;     //A saved form, see saveForm(). The largest group needs about 100
    static constexpr uint32_t SAVE_WAIT_MS = 250U;       //Time loop() has to take a saved form, see handOverSave()
    static constexpr uint32_t LIVE_DATA_MAX_AGE_MS = 250U;   //Older live values are not sent, see liveDataIsFresh()
    //Web server
    static constexpr uint16_t HTTP_PORT = 80U;
    static constexpr BaseType_t HTTPD_CORE = 0;              //With WiFi, away from the flight loop
    static constexpr size_t HTTPD_STACK_SIZE = 8192U;        //Testing shows this could safely be reduced to 6144U without issue.
    static constexpr uint16_t HTTPD_MAX_SOCKETS = 10U;       //lwIP has 16 sockets: httpd keeps 3 for itself and DNS uses 1
    static constexpr uint16_t HTTPD_MAX_URI_HANDLERS = 20U;  //18 are registered
    //Captive portal detection paths, each redirected to the Tuning page
    static constexpr const char* PORTAL_ROOTS[] = {
      "/generate_204",
      "/hotspot-detect.html",
      "/connecttest.txt",
      "/ncsi.txt",
      "/fwlink",
      "/success.txt",
      "/canonical.html"
    };
    //Pages, other than those in Html::PAGES
    static constexpr char STR_PAGE_ROOT[] = "/";
    //Images&Icons
    static constexpr char STR_PAGE_FAVICON[] = "/favicon.ico";
    //Forms
    static constexpr char STR_FORM_SAVE[] = "/SAVE";
    static constexpr char STR_FORM_ESC[] = "/ESC";
    //Shared files
    static constexpr char STR_FILE_CSS[] = "/style.css";
    static constexpr char STR_FILE_JS[] = "/app.js";
    //Handle live updates
    static constexpr char STR_LIVE_UPDATE_MODEL[] = "/MODEL";
    static constexpr char STR_LIVE_UPDATE_STATUS[] = "/STATUSDATA";
    //Strings
    static constexpr char STR_TEXT_PLAIN[] = "text/plain";
    static constexpr char STR_TEXT_HTML[] = "text/html";
    static constexpr char STR_TEXT_CSS[] = "text/css";
    static constexpr char STR_TEXT_JS[] = "text/javascript";
    static constexpr char STR_APP_JSON[] = "application/json";
    static constexpr char STR_LOCATION[] = "Location";
    static constexpr char STR_CACHE_CONTROL[] = "Cache-Control";
    static constexpr char STR_CACHE_ONE_HOUR[] = "max-age=3600";
    static constexpr char STR_HTTP_204[] = "204 No Content";
    static constexpr char STR_HTTP_302[] = "302 Found";
    static constexpr char STR_HTTP_303[] = "303 See Other";
    static constexpr char STR_HTTP_400[] = "400 Bad Request";
    static constexpr char STR_HTTP_503[] = "503 Service Unavailable";
    static constexpr char STR_ESP_TUNING_URL[] = "http://192.168.4.1/tuning";

    /**
    * @brief  What a page's request handler needs: the configurator and which page to send.
    */
    struct PageRoute
    {
      WifiConfig* self;
      Page page;
    };

    //Methods
    void registerUri(const char* const path, const httpd_method_t method, esp_err_t (*const handler)(httpd_req_t* r), void* const context);
    static esp_err_t onSocketOpen(httpd_handle_t hd, int sockfd);
    static esp_err_t handlePage(httpd_req_t* const req);
    esp_err_t sendPage(httpd_req_t* const req, const Page page);
    void sendChunk(const char* const text, const size_t length);
    void sendPiece(const char* const text, const size_t length);
    void sendText(const char* const text);
    void sendNav(const Page page);
    void sendNotice();
    void sendGroup(const Settings::Group group);
    void sendRow(const Settings::Row& row);
    void sendStatus();
    void sendStatusRow(const char* const label, const char* const value);
    static esp_err_t handleFavicon(httpd_req_t* const req);
    static esp_err_t handleCss(httpd_req_t* const req);
    static esp_err_t handleJs(httpd_req_t* const req);
    static esp_err_t sendSharedFile(httpd_req_t* const req, const char* const contentType, const char* const content);
    static esp_err_t handleRoot(httpd_req_t* const req);
    static esp_err_t handleNotFound(httpd_req_t* const req, httpd_err_code_t error);
    static esp_err_t sendRedirect(httpd_req_t* const req);
    //Forms methods
    static esp_err_t handleSave(httpd_req_t* const req);
    static esp_err_t handleEscCalibration(httpd_req_t* const req);
    esp_err_t escForm(httpd_req_t* const req);
    esp_err_t saveForm(httpd_req_t* const req);
    bool receiveForm(httpd_req_t* const req, const size_t length);
    uint32_t splitForm(const size_t length);
    static int32_t hexByte(const char* const text);
    bool handOverSave();
    void applySave();
    const Settings::Row* findRow(const char* const key) const;
    const Settings::Row* checkArg(const char* const key, const char* const value, float* const shown, char* const reason, const size_t reasonSize) const;
    const char* pagePathOf(const Settings::Row* const row) const;
    esp_err_t sendNotSaved(httpd_req_t* const req, const char* const reason, const char* const backPath);
    //Methods for handling live updates
    static esp_err_t handleModelUpdates(httpd_req_t* const req);
    static esp_err_t handleStatusUpdates(httpd_req_t* const req);
    bool buildStatusJson(char* const json, const uint32_t size) const;
    bool liveDataIsFresh() const;
    static esp_err_t sendNoLiveData(httpd_req_t* const req);

    //Variables
    const Settings::Row* m_settings;
    uint32_t m_settingsCount;
    const bool* m_loadedDefault;
    const char* m_boardName;
    WifiState m_state = WifiState::START;
    float* m_batteryVoltage;
    float* m_pitch;
    float* m_roll;
    float* m_yaw;
    const RxBase::RxPacket* m_rcData;
    bool* m_calibrateEsc;
    inline static const char* s_buildIdentity = "";    //Shown on the Status page when not empty, see setBuildIdentity()

    //Objects
    DNSServer dnsServer;
    httpd_handle_t m_httpd = nullptr;
    PageRoute m_pageRoutes[static_cast<uint32_t>(Page::COUNT)] = {};
    httpd_req_t* m_req = nullptr;       //Request being answered in pieces, see sendChunk()
    esp_err_t m_sendResult = ESP_OK;    //ESP_OK until a piece of that reply fails to send
    char m_chunkBuff[CHUNK_BUFF_SIZE] = {0};    //Pieces of that reply, gathered so they go out in fewer, larger sends
    size_t m_chunkLength = 0U;
    char m_saveBody[SAVE_BODY_SIZE] = {0};    //Saved form, split into key, value, key, value... by splitForm()
    uint32_t m_savePairs = 0U;                //Number of keys in m_saveBody
    bool m_escForm = false;                   //The waiting form is an ESC calibration request, see escForm()
    bool m_escRequest = false;                //Its value: true requests calibration, false cancels it
    std::atomic<SaveState> m_saveState{SaveState::IDLE};    //Who may use m_saveBody, see handOverSave()
    std::atomic<uint32_t> m_liveDataMs{0U};                 //millis() when loop() last updated the live values, see doWiFiStateMachine()
};
