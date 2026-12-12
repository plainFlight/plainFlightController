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
* @file   Html.hpp
* @brief  This class contains the HTML, CSS and JS that are sent over WiFi to act as the configurator interface.
* @note   Each page is sent in pieces: the fixed fragments here, and one row for each setting in the settings table.
*/

#pragma once

#include "Settings.hpp"

class Html
{
  protected:
    /**
    * @brief  The pages of the configurator, each with its own address and a button in the nav bar.
    */
    enum class Page : uint32_t
    {
      TUNING = 0U,
      CALIBRATION,
      STATUS,
      COUNT     //Number of pages, not a page
    };

    /**
    * @brief  Address and nav bar text of one page.
    */
    struct PageInfo
    {
      const char* path;
      const char* title;
    };

    //One per Page, in the same order. The nav bar shows the pages in this order
    static constexpr PageInfo PAGES[] = {
      {"/tuning", "Tuning"},
      {"/calibration", "Calibration"},
      {"/status", "Status"},
    };
    static_assert((sizeof(PAGES) / sizeof(PAGES[0])) == static_cast<size_t>(Page::COUNT), "One PAGES entry is needed for each Page");

    /**
    * @brief  Title, page and live line of one group of settings.
    */
    struct GroupInfo
    {
      const char* title;
      Page page;
      const char* live;     //Live values shown above the settings, updated by app.js, or empty
    };

    //One per Settings::Group, in the same order. A page shows its groups in this order
    static constexpr GroupInfo GROUPS[] = {
      {"Pitch Gains", Page::TUNING, ""},
      {"Roll Gains", Page::TUNING, ""},
      {"Yaw Gains", Page::TUNING, ""},
      {"Throttle Point Adjust", Page::TUNING, R"rawliteral(
              <p class="p1">
                Recommend use if D gain alone does not stop speed induced oscillation.
                TPA produces a linear response across entire throttle range.
                TPA reduces P / increases D as throttle increases.
              </p>)rawliteral"},
      {"Rates", Page::TUNING, ""},
      {"Max Self Levelled Angles", Page::TUNING, ""},
      {"Levelled Trims", Page::CALIBRATION, R"rawliteral(
              <p class="p1">
                Current: 
                pitch <span id="modelPitch">0.0</span>&deg;,
                roll <span id="modelRoll">0.0</span>&deg;<br>
                Prophang mode:
                yaw <span id="modelYaw">0.0</span>&deg;
              </p>)rawliteral"},
      {"Servo Trims", Page::CALIBRATION, ""},
      {"Voltage Trim", Page::CALIBRATION, R"rawliteral(
              <p class="p1">
                Calculated: <span id="batteryVolts">0.00</span> Volts<br>
              </p>)rawliteral"},
      {"Auto Launch", Page::TUNING, ""},   
    };
    static_assert((sizeof(GROUPS) / sizeof(GROUPS[0])) == static_cast<size_t>(Settings::Group::COUNT), "One GROUPS entry is needed for each Settings::Group");

    //Page head and header. The firmware version and the board name are sent between the pieces, then the nav bar
    //The shared CSS and JS addresses carry the compile date and time, so a new build cannot use a copy cached from an earlier one
    static constexpr char PAGE_HEAD[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
  <head>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>PlainFlightController Configurator</title>
    <link rel="stylesheet" href="/style.css?b=)rawliteral" __DATE__ " " __TIME__ R"rawliteral(">
  </head>
  <body>
    <div class="page">
      <h1>PlainFlight&#8203;Controller )rawliteral";

    static constexpr char PAGE_BOARD[] PROGMEM = R"rawliteral(<br>Configurator</h1>
      <p>Board )rawliteral";

    static constexpr char NAV_OPEN[] PROGMEM = R"rawliteral(</p>
      <nav class="nav">)rawliteral";

    /**
    * @brief  One nav bar button, filled with snprintf(): class of the current page or empty, path, title.
    */
    static constexpr char NAV_LINK[] PROGMEM = R"rawliteral(
        <a class="nav-btn%s" href="%s">%s</a>)rawliteral";

    static constexpr char NAV_CURRENT[] PROGMEM = " current";

    static constexpr char PAGE_WARNING[] PROGMEM = R"rawliteral(
      </nav>
      <p class="warning">For Safety Remove Propellers.</p>
)rawliteral";

    //Notice of settings that loaded their default at boot. The keys are sent between the pieces, separated by NOTICE_SEPARATOR
    static constexpr char NOTICE_OPEN[] PROGMEM = R"rawliteral(      <p class="notice">Missing or not valid in the settings file, so the default was loaded at boot: )rawliteral";
    static constexpr char NOTICE_SEPARATOR[] PROGMEM = ", ";
    static constexpr char NOTICE_CLOSE[] PROGMEM = R"rawliteral(</p>
)rawliteral";

    //One group of settings. The title, the live line and the rows are sent between the pieces
    static constexpr char GROUP_OPEN[] PROGMEM = R"rawliteral(
      <form action="/SAVE" method="POST">
        <fieldset>
          <legend>)rawliteral";

    static constexpr char GROUP_GRID[] PROGMEM = R"rawliteral(</legend>
          <div class="group">
            <div class="gains-grid">)rawliteral";

    static constexpr char GROUP_CLOSE[] PROGMEM = R"rawliteral(
            </div>
            <div class="btn-row">
              <button type="button" class="action-btn reset-btn" disabled>&#x21BA;</button>
              <button type="submit" class="action-btn save-btn" disabled>Save</button>
            </div>
          </div>
        </fieldset>
      </form>
)rawliteral";

    //ESC calibration on the Calibration page. ESC_REQUEST is sent when no request is pending, ESC_PENDING when one is
    static constexpr char ESC_REQUEST[] PROGMEM = R"rawliteral(
      <form action="/ESC" method="POST">
        <fieldset>
          <legend>ESC Calibration</legend>
          <div class="group">
            <p class="p1">Sets the throttle range of every ESC. At the next power-up every motor output goes to full throttle
              for a few seconds, then to minimum. Unplug USB, then connect the flight battery. The request is cleared
              at that power-up, so calibration runs once.</p>
            <p class="p1"><label><input type="checkbox" name="props" value="on" required> Propellers removed</label></p>
            <input type="hidden" name="calibrate" value="1">
            <div class="btn-row">
              <button type="submit" class="action-btn active esc-btn">Calibrate at next power-up</button>
            </div>
          </div>
        </fieldset>
      </form>
)rawliteral";

    static constexpr char ESC_PENDING[] PROGMEM = R"rawliteral(
      <form action="/ESC" method="POST">
        <fieldset>
          <legend>ESC Calibration</legend>
          <div class="group">
            <p class="notice">ESC calibration will run at the next power-up. Remove the propellers, unplug USB, then connect the flight battery.</p>
            <input type="hidden" name="calibrate" value="0">
            <div class="btn-row">
              <button type="submit" class="action-btn active esc-btn">Cancel calibration</button>
            </div>
          </div>
        </fieldset>
      </form>
)rawliteral";

    /**
    * @brief  One setting, filled with snprintf(): label, label, key, value, min, max, step, label.
    * @note   Each number is printed with the setting's decimal places, so its argument is a pair: decimals, value.
    * @note   This is a printf() format string, so a literal % sign must be written as %%.
    */
    static constexpr char ROW[] PROGMEM = R"rawliteral(
              <div class="gain-row">
                <label>%s</label>
                <div class="container">
                  <div class="info"></div>
                  <div class="quantity">
                    <button type="button" class="minus" aria-label="Decrease %s">&minus;</button>
                    <input class="input-box" type="number" inputmode="decimal" lang="en" name="%s" value="%.*f" min="%.*f" max="%.*f" step="%.*f">
                    <button type="button" class="plus" aria-label="Increase %s">&plus;</button>
                  </div>
                </div>
              </div>)rawliteral";

    //Fixed values on the Status page. The rows are sent between STATUS_OPEN and STATUS_LIVE
    static constexpr char STATUS_OPEN[] PROGMEM = R"rawliteral(
      <fieldset>
        <legend>Board</legend>
        <div class="group">
          <table class="status">)rawliteral";

    /**
    * @brief  One fixed value on the Status page, filled with snprintf(): label, value.
    */
    static constexpr char STATUS_ROW[] PROGMEM = R"rawliteral(
            <tr><th>%s</th><td>%s</td></tr>)rawliteral";

    //Live values on the Status page, updated by app.js. It adds one bar per receiver channel to rcBars
    static constexpr char STATUS_LIVE[] PROGMEM = R"rawliteral(
          </table>
        </div>
      </fieldset>
      <fieldset>
        <legend>Live</legend>
        <div class="group">
          <table class="status">
            <tr><th>Free heap</th><td><span id="freeHeap">0</span> bytes</td></tr>
            <tr><th>Battery</th><td><span id="batteryVolts">0.00</span> Volts</td></tr>
          </table>
        </div>
      </fieldset>
      <fieldset>
        <legend>Receiver Channels</legend>
        <div class="group">
          <p class="rc-help">Range -1024 to +1024, centre 0. A switch reads high above +512 and low below -512.</p>
          <p id="rcStale" class="notice" hidden>No live data from the board. The page pauses while the arm switch is on.</p>
          <div id="rcBars" class="rc-bars"></div>
        </div>
      </fieldset>
)rawliteral";

    static constexpr char PAGE_FOOTER[] PROGMEM = R"rawliteral(
      <p class="footer">Copyright 2025, 2026 P.Cook (alias 'plainFlight')<br><br>
        https://github.com/plainFlight 
        plainFlightController is licensed under the GNU General Public License v3.0<br><br>
        USE AT YOUR OWN RISK & LIABILITY</p>
    </div>
    <script src="/app.js?b=)rawliteral" __DATE__ " " __TIME__ R"rawliteral("></script>
  </body>
</html>
)rawliteral";

    /**
    * @brief  Reply to a save that was refused. The reason, then the path of the page to go back to, are sent between the pieces.
    */
    static constexpr char NOT_SAVED_OPEN[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
  <head>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>PlainFlightController Configurator</title>
  </head>
  <body>
    <p>Not saved: )rawliteral";

    static constexpr char NOT_SAVED_LINK[] PROGMEM = R"rawliteral(</p>
    <p><a href=")rawliteral";

    static constexpr char NOT_SAVED_CLOSE[] PROGMEM = R"rawliteral(">Back to the configurator</a></p>
  </body>
</html>
)rawliteral";

    //Served as /style.css
    static constexpr char STYLE_CSS[] PROGMEM = R"rawliteral(
      *, *::before, *::after {
        box-sizing: border-box;
        margin: 0;
        padding: 0;
      }

      body {
        min-height: 100vh;
        display: flex;
        flex-direction: column;
        align-items: center;
        justify-content: center;
        background-color: #f0f0f0;
        font-family: sans-serif;
        padding: 0;
      }

      h1 {
        border: 4px solid powderblue;
        background-color: gray;
        color: white;
        padding: 20px;
        width: 90vw;
        margin: 0 auto 2rem;
        /* Better sizing: constrains to container while maximizing */
        font-size: clamp(1.5rem, 8vw, 3.5rem);
        line-height: 1.2;
        word-wrap: break-word;
        overflow-wrap: break-word;
        font-family: verdana;
        text-align: center;
      }

      fieldset {
        position: relative;
        background-color: ghostwhite;
        border-radius: 8px;
        width: 90vw;
        margin: 10px auto;
        padding: 10px 10px 24px 10px;
        border: 1px solid #ccc;
      }

      fieldset.locked .group::after {
        content: '';
        position: absolute;
        inset: 0;
        background-color: rgba(0, 0, 0, 0.15);
        border-radius: 6px;
        pointer-events: none;
      }

      fieldset.locked .group {
        pointer-events: none;
      }

      legend {
        text-align: left;
        margin: 0;
        margin-bottom: 1em;
        background-color: gray;
        font-weight: bold;
        color: white;
        padding: 5px 10px;
        border: 3px solid powderblue;
      }

      button, input, a {
        touch-action: manipulation;
      }

      p.warning {
        color: red;
        font-weight: bold;
        margin-bottom: 1rem;
      }

      p.notice {
        color: #b35900;
        font-weight: bold;
        margin-bottom: 1rem;
      }

      .nav {
        display: flex;
        justify-content: center;
        gap: 10px;
        width: 90vw;
        margin: 0.75rem auto 1rem;
      }

      .nav-btn {
        flex: 1;
        max-width: 200px;
        padding: 12px 0;
        border-radius: 5px;
        background-color: #bbb;
        color: #fff;
        font-weight: bold;
        text-decoration: none;
        box-shadow: 0 5px 10px rgba(0, 0, 0, 0.1);
      }

      .nav-btn.current {
        background-color: #007bff;
      }

      table.status {
        margin: 1rem auto 0;
        border-collapse: collapse;
        text-align: left;
      }

      table.status th,
      table.status td {
        padding: 6px 12px;
      }

      table.status th {
        color: #333;
      }

      p.rc-help {
        font-size: 14px;
        color: #333;
        margin: 0 0 0.5rem;
      }

      .rc-bars.stale {
        opacity: 0.4;
      }

      .rc-bars {
        display: flex;
        flex-direction: column;
        gap: 6px;
        margin-top: 1rem;
        width: 70vw;
      }

      .rc-row {
        display: flex;
        align-items: center;
        gap: 10px;
      }

      .rc-ch,
      .rc-val {
        width: 3em;
        flex-shrink: 0;
        font-size: 14px;
        color: #333;
      }

      .rc-bar {
        position: relative;
        flex: 1;
        height: 14px;
        background-color: #fff;
        border-radius: 3px;
        overflow: hidden;
      }

      /* Switch thresholds at -512 and +512, drawn above the fill */
      .rc-bar::before {
        content: '';
        position: absolute;
        left: 25%;
        width: 50%;
        top: 0;
        bottom: 0;
        box-sizing: border-box;
        border-left: 1px solid #ccc;
        border-right: 1px solid #ccc;
        z-index: 1;
      }

      .rc-bar::after {
        content: '';
        position: absolute;
        left: 50%;
        top: 0;
        bottom: 0;
        width: 1px;
        background-color: #999;
      }

      .rc-fill {
        position: absolute;
        top: 0;
        bottom: 0;
        left: 50%;
        width: 0;
        background-color: #007bff;
      }

      p.footer {
        border: 4px solid powderblue;
        background-color: gray;
        color: white;
        width: 90vw;
        margin: 2rem auto;
        padding: 20px;
        font-size: clamp(1.1rem, 4vw, 1.6rem);
        line-height: 1.8;
        text-align: center;
      }

      .page {
        width: 100%;
        text-align: center;
        margin: 0 auto;
      }

      .group {
        position: relative;
        background-color: #e8e8e8;
        border-radius: 6px;
        padding: 0 16px 10px 16px;
        display: inline-block;
      }

      .gains-grid {
        display: flex;
        flex-direction: column;
        gap: 2rem;
        margin-top: 2rem;
      }

      .gain-row {
        display: flex;
        align-items: center;
        justify-content: center;
        gap: 1rem;
        padding: 1.6rem 0 0 0;
      }

      .gain-row label {
        font-weight: bold;
        color: #333;
        flex-shrink: 0;
      }

      .container {
        position: relative;
        display: flex;
        flex-direction: column;
        align-items: center;
      }

      .quantity {
        display: flex;
        align-items: center;
        justify-content: center;
        box-shadow: 0 5px 10px rgba(0, 0, 0, 0.1);
        border-radius: 5px;
        overflow: hidden;
        background-color: #fff;
      }

      .quantity button {
        width: 45px;
        height: 45px;
        border: none;
        background-color: #eee;
        color: #333;
        font-size: 20px;
        cursor: pointer;
        transition: background-color 0.2s;
      }

      .quantity button:hover {
        background-color: #ddd;
      }

      .quantity input {
        width: 60px;
        height: 45px;
        text-align: center;
        border: none;
        font-size: 18px;
        color: #333;
        outline: none;
      }

      input[type="number"] {
        -moz-appearance: textfield;
        appearance: textfield;
      }

      input::-webkit-outer-spin-button,
      input::-webkit-inner-spin-button {
        -webkit-appearance: none;
        margin: 0;
      }

      input[name="Batt Scale"] {
        width: 100px;
        min-width: 100px;
      }

      .input-box {
        font-weight: normal;
      }

      .input-box:focus {
        font-weight: bold;
      }

      .input-box.changed {
        font-weight: bold;
      }

      .input-box.invalid {
        box-shadow: inset 0 0 0 2px #ff4d4d !important;
        border-radius: 0;
      }

      .info {
        position: absolute;
        bottom: 100%;
        left: 50%;
        transform: translateX(-50%) translateY(5px);
        white-space: nowrap;
        margin-bottom: 12px;
        visibility: hidden;
        opacity: 0;
        font-size: 1rem;
        color: #666;
        transition: opacity 0.25s ease, transform 0.25s ease;
      }

      .info.visible {
        visibility: visible;
        opacity: 1;
        transform: translateX(-50) translateY(0);
      }

      .btn-row {
        display: flex;
        align-items: center;
        justify-content: center;
        gap: 10px;
        margin-top: 30px;
        margin-bottom: 12px;
      }

      .action-btn {
        border: none;
        border-radius: 5px;
        height: 45px;
        color: #fff;
        font-weight: bold;
        box-shadow: 0 5px 10px rgba(0, 0, 0, 0.1);
        transition: all 0.3s ease;
        background-color: #bbb;
        cursor: not-allowed;
      }

      .action-btn.active {
        cursor: pointer;
      }

      .save-btn {
        width: 150px;
        font-size: 16px;
      }

      .save-btn.active {
        background-color: #007bff;
      }

      .save-btn.active:hover {
        background-color: #0056b3;
        box-shadow: 0 5px 15px rgba(0, 123, 255, 0.3);
      }

      .reset-btn {
        width: 45px;
        font-size: 24px;
      }

      .reset-btn.active {
        background-color: #e67e00;
      }

      .reset-btn.active:hover {
        background-color: #cf6f00;
        box-shadow: 0 5px 15px rgba(230, 126, 0, 0.3);
      }

      .esc-btn {
        padding: 0 16px;
        font-size: 16px;
      }

      .esc-btn.active {
        background-color: #c0392b;
      }
)rawliteral";

    //Served as /app.js
    static constexpr char APP_JS[] PROGMEM = R"rawliteral(
      document.querySelectorAll("form fieldset").forEach(initFieldset);
      let audioCtx = null;
      let submitting = false;

      function playClick() {
        if (!audioCtx)
            audioCtx = new (window.AudioContext || window.webkitAudioContext)();

        const osc = audioCtx.createOscillator();
        const gain = audioCtx.createGain();
        osc.type = "triangle";
        osc.frequency.setValueAtTime(1400, audioCtx.currentTime);
        osc.frequency.exponentialRampToValueAtTime(
            800,
            audioCtx.currentTime + 0.012
        );

        gain.gain.setValueAtTime(0.035, audioCtx.currentTime);
        gain.gain.exponentialRampToValueAtTime(
            0.0001,
            audioCtx.currentTime + 0.012
        );

        osc.connect(gain);
        gain.connect(audioCtx.destination);
        osc.start();
        osc.stop(audioCtx.currentTime + 0.012);
      }

      function initFieldset(fieldset) {
        const saveBtn = fieldset.querySelector(".save-btn");
        const resetBtn = fieldset.querySelector(".reset-btn");

        if (!saveBtn) {
          // Not a settings group, e.g. ESC calibration: keep scroll position across reload
          fieldset.closest("form").addEventListener("submit", () => {
            sessionStorage.setItem("scrollY", window.scrollY);
          });
          return;
        }

        resetBtn.addEventListener("click", () => {
          if (resetBtn.disabled) 
            return;

          playClick();
          fieldset.querySelectorAll(".input-box").forEach(i => {
            i.value = i.dataset.initial;
            i.classList.remove("changed", "invalid");
          });

          fieldset.querySelectorAll(".info").forEach(info => {
            info.classList.remove("visible");
          });

          saveBtn.disabled = true;
          saveBtn.classList.remove("active");
          resetBtn.disabled = true;
          resetBtn.classList.remove("active");
          unlockAllFieldsets();
        });

        fieldset.closest("form").addEventListener("submit", (e) => {
          if (saveBtn.disabled) {
            e.preventDefault();
            return;
          }

          playClick();
          submitting = true;
          sessionStorage.setItem("scrollY", window.scrollY);

          fieldset.querySelectorAll(".input-box").forEach((i) => {
            i.value = i.value.replace(",", ".");
          });
        });

        function lockOtherFieldsets(activeFieldset) {
          document.querySelectorAll("fieldset").forEach((el) => {
            if (el !== activeFieldset) {
              el.classList.add("locked");
              el.querySelectorAll(".input-box, .minus, .plus, .save-btn").forEach(
                (btn) => {
                  btn.disabled = true;
                }
              );
            }
          });
        }

        function unlockAllFieldsets() {
          document.querySelectorAll("fieldset").forEach((el) => {
            el.classList.remove("locked");
            el.querySelectorAll(".input-box, .minus, .plus").forEach((btn) => {
              btn.disabled = false;
            });
          });
        }

        fieldset.querySelectorAll(".input-box").forEach((input) => {
          const minus = input.closest(".quantity").querySelector(".minus");
          const plus = input.closest(".quantity").querySelector(".plus");
          const infoBox = input.closest(".container").querySelector(".info");
          const initial = parseFloat(input.value);
          const min = parseValue(input.min);
          const max = parseValue(input.max);
          const step = parseValue(input.step) || 1;
          const decimals = step.toString().includes(".") ? step.toString().split(".")[1].length : 0;

          function updateInfoBox() {
            infoBox.textContent = `${initial} [${min} / ${max}]`;
            infoBox.classList.toggle(
              "visible",
              document.activeElement === input || parseFloat(input.value) !== initial
            );
          }

          // A number with at most as many decimal places as the step, e.g. -12.5 when the step is 0.1
          const pattern = (decimals > 0) ? new RegExp(`^-?\\d+(\\.\\d{1,${decimals}})?$`) : /^-?\d+$/;

          function validate() {
            const text = input.value.replace(',', '.');
            const val = parseFloat(text);
            const isInvalid = !pattern.test(text) || val < min || val > max;
            input.classList.toggle("invalid", isInvalid);
            input.classList.toggle("changed", val !== parseFloat(input.dataset.initial));
            updateSaveBtn();
          }

          function updateSaveBtn() {
            const allInputs = [...fieldset.querySelectorAll(".input-box")];
            const anyChanged = allInputs.some(i => parseFloat(i.value.replace(',', '.')) !== parseFloat(i.dataset.initial));
            const anyInvalid = allInputs.some(i => i.classList.contains("invalid"));
            const enable = anyChanged && !anyInvalid;
            saveBtn.disabled = !enable;
            saveBtn.classList.toggle("active", enable);
            resetBtn.disabled = !anyChanged;
            resetBtn.classList.toggle("active", anyChanged);

            if (anyChanged) {
              lockOtherFieldsets(fieldset);
            } else {
              unlockAllFieldsets();
            }
          }

          function adjust(delta) {
            const val = parseValue(input.value);
            if (isNaN(val))
                return;

            playClick();            
            const newValue = val + delta;
            if (newValue < min || newValue > max)
                return;

            input.value = Number(newValue.toFixed(decimals));
            validate();
            updateInfoBox();
          }

          minus.addEventListener("click", () => adjust(-step));
          plus.addEventListener("click", () => adjust(step));

          input.addEventListener("input", () => {
            validate();
            updateInfoBox();
          });          
          input.addEventListener("focus", updateInfoBox);
          input.addEventListener("blur", () => {
            if (input.value === "") {
              input.value = initial;
              validate();
            }
            updateInfoBox();
          });
          input.addEventListener("keydown", (e) => {
            if (e.key === "Enter") {
              e.preventDefault();
              validate();
            }
          });

          input.dataset.initial = initial;
        });
      }

      function parseValue(str) {
        return parseFloat(str.replace(",", "."));
      }

      // Call this whenever saveBtn state changes in any fieldset
      function isAnyFieldsetDirty() {
        return [...document.querySelectorAll(".save-btn")].some((btn) =>
          btn.classList.contains("active")
        );
      }

      document.querySelectorAll(".nav-btn").forEach((link) => {
          link.addEventListener("click", (e) => {
            if (isAnyFieldsetDirty() && !confirm("You have unsaved changes.\nLeave this page?")) {
                e.preventDefault();
            }
          });
        });

      let lastTap = 0;

      document.addEventListener(
        "touchend",
        (e) => {
          const now = Date.now();
          if (now - lastTap < 300) {
            e.preventDefault();
          }
          lastTap = now;
        },
        { passive: false }
      );

      // Warn before leaving a page with unsaved edits, by a nav button, the back button or a reload
      window.addEventListener("beforeunload", (e) => {
        if (!submitting && isAnyFieldsetDirty()) {
          e.preventDefault();
          e.returnValue = "";
        }
      });

      function setText(id, text) {
        const el = document.getElementById(id);

        if (el && el.textContent !== text) {
          el.textContent = text;
        }
      }

      // Fetch live data, show it, then fetch again after intervalMs.
      // A fetch with no reply is abandoned after 2 s, so polling resumes once the board answers again
      async function poll(url, show, intervalMs) {
        const controller = new AbortController();
        const timer = setTimeout(() => controller.abort(), 2000);

        try {
          const response = await fetch(url, { signal: controller.signal });

          if (!response.ok) {
            throw new Error("HTTP " + response.status);
          }

          show(await response.json());
        } catch (error) {
          console.error("Failed to update from " + url + ":", error);
        } finally {
          clearTimeout(timer);
        }

        setTimeout(() => poll(url, show, intervalMs), intervalMs);
      }

      function showModel(data) {
        setText("modelPitch", Number(data.pitch).toFixed(1));
        setText("modelRoll", Number(data.roll).toFixed(1));
        setText("modelYaw", Number(data.yaw).toFixed(1));
        setText("batteryVolts", Number(data.volts).toFixed(2));
      }

      let lastStatusMs = Date.now();

      // The board stops answering while it is out of the configurator, for example while the arm switch is on
      function showStaleStatus() {
        const stale = (Date.now() - lastStatusMs) > 1500;

        document.getElementById("rcBars").classList.toggle("stale", stale);
        document.getElementById("rcStale").hidden = !stale;
      }

      // Each bar is centred, filling right for a positive channel value and left for a negative one
      function showStatus(data) {
        const bars = document.getElementById("rcBars");
        
        lastStatusMs = Date.now();
        setText("freeHeap", String(data.heap));
        setText("batteryVolts", Number(data.volts).toFixed(2));

        if (bars.children.length !== data.rc.length) {
          bars.innerHTML = "";
          data.rc.forEach((value, i) => {
            const row = document.createElement("div");
            row.className = "rc-row";
            row.innerHTML = `<span class="rc-ch">${i + 1}</span><div class="rc-bar"><div class="rc-fill"></div></div><span class="rc-val"></span>`;
            bars.appendChild(row);
          });
        }

        data.rc.forEach((value, i) => {
          const row = bars.children[i];
          const half = Math.min(Math.abs(value), 1024) / 1024 * 50;
          const fill = row.querySelector(".rc-fill");
          const text = row.querySelector(".rc-val");

          fill.style.left = (value < 0 ? 50 - half : 50) + "%";
          fill.style.width = half + "%";

          if (text.textContent !== String(value)) {
            text.textContent = String(value);
          }
        });
      }

    window.addEventListener("load", () => {
      const y = sessionStorage.getItem("scrollY");

      if (y !== null) {
          window.scrollTo(0, parseInt(y));
          sessionStorage.removeItem("scrollY");
      }
    });

    // Each page polls only its own live data
    if (document.getElementById("modelPitch")) {
      poll("/MODEL", showModel, 500);
    }

    if (document.getElementById("rcBars")) {
      poll("/STATUSDATA", showStatus, 100);
      setInterval(showStaleStatus, 250);
    }
)rawliteral";
};
