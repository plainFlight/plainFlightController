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

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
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

    // Set these to your desired credentials. The network name is SSID_PREFIX followed by the board name.
    static constexpr char SSID_PREFIX[] = "PlainFlight-";
    static constexpr uint32_t SSID_SIZE = 33U;    //32 characters at most, and the terminator
    static constexpr char PASSWORD[] = "12345678";
    static constexpr uint32_t ROW_BUFF_SIZE = 700U;      //One setting on the web page, see Html::ROW
    static constexpr uint32_t REASON_BUFF_SIZE = 96U;    //Why a save was refused
    static constexpr uint32_t NAV_BUFF_SIZE = 96U;       //One nav bar button, see Html::NAV_LINK
    static constexpr uint32_t STATUS_BUFF_SIZE = 160U;   //One fixed value on the Status page, see Html::STATUS_ROW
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
    static constexpr char STR_ESP_TUNING_URL[] = "http://192.168.4.1/tuning";

    //Methods
    void sendPage(const Page page);
    void sendText(const char* const text);
    void sendNav(const Page page);
    void sendNotice();
    void sendGroup(const Settings::Group group);
    void sendRow(const Settings::Row& row);
    void sendStatus();
    void sendStatusRow(const char* const label, const char* const value);
    void sendSharedFile(const char* const contentType, const char* const content);
    void handleRoot();
    void handleNotFound();
    //Forms methods
    void handleSave();
    void handleEscCalibration();
    const Settings::Row* findRow(const String& key) const;
    const char* pagePathOf(const Settings::Row* const row) const;
    const Settings::Row* checkArg(const int32_t index, float* const shown, char* const reason, const size_t reasonSize);
    void sendNotSaved(const char* const reason, const char* const backPath);
    //Methods for handling live updates
    void handleModelUpdates();
    void handleStatusUpdates();

    //Variables
    const Settings::Row* m_settings;
    uint32_t m_settingsCount;
    const bool* m_loadedDefault;
    const char* m_boardName;
    WifiState m_state = WifiState::START;
    bool m_dataUpdated = false;
    float* m_batteryVoltage;
    float* m_pitch;
    float* m_roll;
    float* m_yaw;
    const RxBase::RxPacket* m_rcData;
    bool* m_calibrateEsc;
    inline static const char* s_buildIdentity = "";    //Shown on the Status page when not empty, see setBuildIdentity()

    //Objects
    DNSServer dnsServer;
    WebServer server = WebServer(80);
};