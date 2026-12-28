# Capture recipes

Run by the `iru-evidence-collector` agent into a temp folder outside the repository (for example `mktemp -d`). Every item
is tied to one acceptance criterion.

## Per type

- **screenshot**: reuse, in order, the captures folder passed in (`iru-code` Step 7b's copy), `.ui-screenshots/`, or the
  committed `images/ui/`, one per criterion/state, `ltr`
  and light theme by default. If none exist, run the UI (Playwright `page.screenshot`, `xcrun simctl io <device> screenshot`,
  `adb exec-out screencap -p`) against the local app.
- **video**: Playwright `recordVideo`, `xcrun simctl io <device> recordVideo <file>`, `adb shell screenrecord` (then
  `adb pull`), VHS (`vhs <tape>`) for terminal UIs.
- **gif**: convert a recording with `ffmpeg -i in.mp4 -vf "fps=10,scale=800:-1:flags=lanczos" -t 15 out.gif`; cap at 15 s,
  10 MB and 800 px wide (reduce fps/scale until it fits, else report not captured).
- **curl**: start the service locally with fixture data, run the cURL command for the `api` criterion, keep the command, the
  status line and a trimmed body (first ~40 lines).
- **cli**: run the built binary with the criterion's arguments; keep the command, trimmed output and the exit code.
- **data / performance / automated-test**: short text evidence (query and result rows, measured figures against the
  threshold, test names and pass counts).

## Not captured

If the environment cannot produce an item (missing `ffmpeg`, no simulator/emulator, service will not start, no display),
do not invent it: report `not captured - <reason>` for that criterion and continue with the others.

## Secret redaction

Replace with `<redacted>` the values of `Authorization` headers, cookies and `Set-Cookie`, bearer/API tokens, API keys,
passwords, client secrets and connection-string credentials, in commands, headers, bodies and logs
(for example `Authorization: <redacted>`). Never include `.env` contents. If an image shows a secret, mark it
`not captured - contains secrets`.
