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
* @file   Html.hpp
* @brief  This class contains the HTML, CSS and JS that are sent over WiFi to act as the configurator interface.
* @note   The page is sent in pieces: the fixed fragments here, and one row for each setting in the settings table.
*/

#pragma once

#include "Settings.hpp"

class Html
{
  protected:
    /**
    * @brief  Title and live line of one group of settings.
    */
    struct GroupInfo
    {
      const char* title;
      const char* live;     //Live values shown above the settings, updated by app.js, or empty
    };

    //One per Settings::Group, in the same order
    static constexpr GroupInfo GROUPS[] = {
      {"Pitch Gains", ""},
      {"Roll Gains", ""},
      {"Yaw Gains", ""},
      {"Rates", ""},
      {"Max Self Levelled Angles", ""},
      {"Levelled Trims", R"rawliteral(
              <p class="p1">
                Current: 
                pitch <span id="modelPitch">0.0</span>&deg;,
                roll <span id="modelRoll">0.0</span>&deg;<br>
                Prophang mode:
                yaw <span id="modelYaw">0.0</span>&deg;
              </p>)rawliteral"},
      {"Servo Trims", ""},
      {"Voltage Trim", R"rawliteral(
              <p class="p1">
                Calculated: <span id="batteryVolts">0.00</span> Volts<br>
              </p>)rawliteral"},
      {"Auto Launch", ""},   
    };
    static_assert((sizeof(GROUPS) / sizeof(GROUPS[0])) == static_cast<size_t>(Settings::Group::COUNT), "One GROUPS entry is needed for each Settings::Group");

    //Page head and header. The firmware version and the board name are sent between the pieces
    static constexpr char PAGE_HEAD[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
  <head>
    <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
    <title>PlainFlightController Configurator</title>
    <link rel="stylesheet" href="/style.css">
  </head>
  <body>
    <div class="page">
      <h1>PlainFlight&#8203;Controller )rawliteral";

    static constexpr char PAGE_BOARD[] PROGMEM = R"rawliteral(<br>Configurator</h1>
      <p>Board )rawliteral";

    static constexpr char PAGE_WARNING[] PROGMEM = R"rawliteral(</p>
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

    static constexpr char PAGE_FOOTER[] PROGMEM = R"rawliteral(
      <p class="footer">Copyright 2025 P.Cook (alias 'plainFlight')<br><br>
        https://github.com/plainFlight 
        plainFlightController is licensed under the GNU General Public License v3.0<br><br>
        USE AT YOUR OWN RISK & LIABILITY</p>
    </div>
    <script src="/app.js"></script>
  </body>
</html>
)rawliteral";

    /**
    * @brief  Reply to a save that was refused. The reason is sent between the pieces.
    */
    static constexpr char NOT_SAVED_OPEN[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
  <head>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>PlainFlightController Configurator</title>
  </head>
  <body>
    <p>Not saved: )rawliteral";

    static constexpr char NOT_SAVED_CLOSE[] PROGMEM = R"rawliteral(</p>
    <p><a href="/main">Back to the configurator</a></p>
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

)rawliteral";

    //Served as /app.js
    static constexpr char APP_JS[] PROGMEM = R"rawliteral(
      document.querySelectorAll("fieldset").forEach(initFieldset);
      let audioCtx = null;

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

          function validate() {
            input.value = input.value.replace(/(?!^)-/g, "");
            const val = parseFloat(input.value.replace(',', '.'));
            const isInvalid = isNaN(val) || val < min || val > max || String(val) !== input.value.replace(',', '.');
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
            input.value = input.value.replace(/[^0-9\-\.]/g, "");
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

      document
        .querySelectorAll('a[href="javascript:window.location.reload();"]')
        .forEach((link) => {
          link.addEventListener("click", (e) => {
            if (isAnyFieldsetDirty()) {
              if (!confirm("You have unsaved changes.\nRefresh anyway?")) {
                e.preventDefault();
              }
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

      async function updateModelAttitude() {
        try {
          const response = await fetch("/MODEL");

          if (!response.ok) {
            throw new Error("HTTP " + response.status);
          }

          const data = await response.json();
          const pitch = document.getElementById("modelPitch");
          const roll = document.getElementById("modelRoll");
          const yaw = document.getElementById("modelYaw");
          const volts = document.getElementById("batteryVolts");
          const focused = document.activeElement;
          const newPitch = Number(data.pitch).toFixed(1);
          const newRoll = Number(data.roll).toFixed(1);
          const newYaw = Number(data.yaw).toFixed(1);
          const newVolts = Number(data.volts).toFixed(2);

          if (pitch.textContent !== newPitch) {
            pitch.textContent = newPitch;
          }

          if (roll.textContent !== newRoll) {
            roll.textContent = newRoll;
          }

          if (yaw.textContent !== newYaw) {
            yaw.textContent = newYaw;
          }

          if (volts.textContent !== newVolts) {
            volts.textContent = newVolts;
          }

        } catch (error) {
          console.error("Failed to update model attitude:", error);
        }
      }

    window.addEventListener("load", () => {
      const y = sessionStorage.getItem("scrollY");

      if (y !== null) {
          window.scrollTo(0, parseInt(y));
          sessionStorage.removeItem("scrollY");
      }
    });

    updateModelAttitude();
    setInterval(updateModelAttitude, 500);
)rawliteral";
};
