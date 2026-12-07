# User studies in the browser

Live at <https://studies.abdurrahmanaderinto.com>. The same study scripts and `bteleop` code as the desktop launcher,
running **in the participant's browser** (Python through Pyodide, PyBullet compiled to WebAssembly). The server only
serves files and stores results, so network delay never enters the control loop.

## Pages

- **Home**: choose Simulation or User studies.
- **Simulation** (`#sim`), for demonstrations: pick a surface, a method (baseline, A, B, C, X), path help, and who drives
  (DualSense, 8BitDo / Xbox pad, keyboard, or one of two automatic operators). Live force numbers and a chart during the
  run; afterwards a table comparing the runs of this visit and a CSV download. Nothing is saved on the server, no code is
  needed, and these numbers are never shown during a study.
- **User studies** (`#studies`): the study manager described below. An experimenter link with `#code=...` opens it.

## Running a session

1. Chrome or Edge on a computer. DualSense on a **USB cable**; close Steam, DS4Windows and DSX.
2. Open the site, press **Connect pad** and pick the controller (once per computer), then **Feel test**.
3. Type the **experimenter code**, the participant ID, and press **Start session**.
   - Without the code the session is practice: nothing is saved.
   - For a remote participant send `https://studies.abdurrahmanaderinto.com/#code=<code>`. Anyone holding that link can
     add data and read the files of a participant ID, so send it only to participants and change the code afterwards.
4. Keep the tab visible during a trial. Wait for **All data saved** before closing the page.

DualSense sessions are stored under `results/`, keyboard and gamepad sessions under `results_test/`, as on the desktop.
Download everything from `/admin/results.zip` (user `admin`), unzip, and analyse with the unchanged script:

    python ../user-studies/analyze.py --results <unzipped>/results

The two passwords are the environment variables `SERVICE_PASSWORD_EXPERIMENTER` and `SERVICE_PASSWORD_64_ADMIN` of the
Coolify application.

## What is the same, what differs

Same code: controller, force observer, surfaces, trial loop, scoring, condition order, briefings, questionnaires, file
layout. Checked with the study 1 dry run: conditions A, B and C give identical metrics to the desktop; the baseline
(a 110 N impact) differs in the fourth significant figure.

Differs:
- The picture is drawn with Three.js from the same shapes, poses and camera frames; lighting is not identical.
- No per-trial dashboard PNGs (matplotlib is not shipped to the browser); the 240 Hz traces are saved as usual.
- `timing.csv` (new) records each trial's real-time factor. **Check it before using a participant's data**: below about
  0.95 that computer showed the arm in slow motion.
- The pad is switched off whenever a question is on screen.
- DualSense over WebHID sends the same 48 bytes as `pydualsense` (checked in code); **how it feels has not been compared
  on hardware.** Do that on the first computer before collecting data.

## Develop

    python test_server.py
    python make_bundle.py --data <pybullet_data folder> --out site
    SITE_DIR=site EXPERIMENTER_CODE=x ADMIN_PASSWORD=y python server.py      # http://localhost:8000

After changing `bteleop/`, run `make sync-src` as usual; the web app packs `src/` and `user-studies/` at build time.
The PyBullet wheel in `wheel/` is rebuilt with the command at the top of `wheel/Dockerfile`.

## Deploying a change

Coolify builds the branch `web-studies-deploy` (Docker Compose build pack, `/docker-compose.coolify.yml`). The
repository is public, so that branch holds only what the site needs. Commit your change, then:

    sh phase4-package/web-studies/publish.sh

Do not deploy while a session is running: a restart interrupts saving until the new container is up.
