// Copyright 2026 Kaan Ural
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The cell viewer's page: draws what cell_view sends. Every text and colour
// is decided in view_logic.py; this file only puts them on the screen, and
// keeps the camera streams connected.

(function () {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const RETRY_MS = 2000;
  const cams = {};   // name -> {el, img, url, tone}

  function setText(el, text) {
    if (el.textContent !== text) {
      el.textContent = text;
    }
  }

  function fmt(v, digits) {
    return v === null || v === undefined ? '-' : v.toFixed(digits);
  }

  // ── cameras ──────────────────────────────────────────────────────────

  function addCamera(cfg) {
    const el = $('cam-template').content.firstElementChild.cloneNode(true);
    el.id = 'cam-' + cfg.name;
    el.querySelector('.cam-label').textContent = cfg.label;
    const img = el.querySelector('img');
    img.alt = cfg.label;
    const cam = {el: el, img: img, url: cfg.stream, tone: 'idle', retry: null};
    img.addEventListener('error', () => scheduleRetry(cam));
    cams[cfg.name] = cam;
    $('cams').appendChild(el);
    connect(cam);
  }

  function connect(cam) {
    clearTimeout(cam.retry);
    cam.retry = null;
    cam.img.src = cam.url + '?t=' + Date.now();
  }

  function scheduleRetry(cam) {
    if (!cam.retry) {
      cam.retry = setTimeout(() => connect(cam), RETRY_MS);
    }
  }

  function renderCamera(name, v) {
    const cam = cams[name];
    if (!cam) {
      return;
    }
    // A stream that comes back after a failure needs a new request.
    if (cam.tone === 'bad' && v.tone !== 'bad') {
      connect(cam);
    }
    cam.tone = v.tone;
    cam.el.dataset.tone = v.tone;
    setText(cam.el.querySelector('.cam-text'), v.text);
    setText(cam.el.querySelector('.overlay-text'), v.text);
  }

  // ── state ────────────────────────────────────────────────────────────

  function renderJoints(joints) {
    const list = $('joints');
    if (list.children.length !== joints.length) {
      list.replaceChildren(...joints.map((j) => {
        const li = document.createElement('li');
        li.innerHTML = '<span class="j-name"></span><span class="j-track">' +
          '<span class="j-zone j-lo"></span><span class="j-zone j-hi"></span>' +
          '<span class="j-mark"></span></span><span class="j-deg"></span>';
        return li;
      }));
    }
    joints.forEach((j, i) => {
      const li = list.children[i];
      li.dataset.tone = j.tone;
      setText(li.querySelector('.j-name'), j.name);
      setText(li.querySelector('.j-deg'), j.deg.toFixed(0) + '°');
      const zone = (Math.min(0.5, j.margin_frac * 2) * 100).toFixed(1) + '%';
      li.querySelector('.j-lo').style.width = zone;
      li.querySelector('.j-hi').style.width = zone;
      li.querySelector('.j-mark').style.left = (j.frac * 100).toFixed(1) + '%';
      li.title = j.name + ': ' + j.room_deg.toFixed(0) + '° from the nearer limit';
    });
  }

  function renderSession(id, v, link) {
    const li = $(id);
    li.dataset.tone = v.tone;
    setText(li.querySelector('.s-state'), v.state);
    setText(li.querySelector('.s-reason'), v.reason);
    const linkEl = li.querySelector('.s-link');
    if (linkEl) {
      setText(linkEl, link ? 'headset: ' + link.text : '');
    }
  }

  function render(s) {
    $('mode').dataset.tone = s.mode.tone;
    setText($('mode-name'), s.mode.name);
    setText($('mode-text'), s.mode.text);
    $('robot-chip').dataset.tone = s.robot.tone;
    setText($('robot-text'), s.robot.text);

    const ee = s.robot.ee_mm;
    setText($('ee'), ee ? ee.map((v) => v.toFixed(0)).join('  ') + ' mm' : '-');
    setText($('lead'), s.robot.lead_mm === null ? '-' : fmt(s.robot.lead_mm, 1) + ' mm');
    setText($('force'), s.robot.force_n === null ? '-' : fmt(s.robot.force_n, 1) + ' N');
    setText($('gripper'), s.gripper_mm === null ? '-' : fmt(s.gripper_mm, 1) + ' mm');
    renderJoints(s.joints);
    renderSession('s-teleop', s.teleop, s.teleop.link);
    renderSession('s-track', s.track);
    renderSession('s-grip', s.grip);
    Object.keys(s.cams).forEach((name) => renderCamera(name, s.cams[name]));
  }

  function lost() {
    $('mode').dataset.tone = 'bad';
    setText($('mode-name'), 'Viewer offline');
    setText($('mode-text'), 'cell_view is not answering - retrying');
    $('robot-chip').dataset.tone = 'bad';
    setText($('robot-text'), 'no data');
  }

  // ── start ────────────────────────────────────────────────────────────

  fetch('config.json')
    .then((r) => r.json())
    .then((cfg) => cfg.cameras.forEach(addCamera))
    .catch((err) => console.error('no camera list: ' + err));
  const events = new EventSource('events');
  events.onmessage = (e) => render(JSON.parse(e.data));
  events.onerror = lost;   // EventSource reconnects by itself
})();
