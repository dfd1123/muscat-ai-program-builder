# AI Program Builder — Muscat plugin

A Muscat plugin: `manifest.json`, a React UI in `ui/*.tsx`, and a backend whose type is `runtime` in `manifest.json`.
`README.md` (English, the fallback) and `README.ko.md` are the operator-facing manual, kept in step (they ship in the ZIP and Muscat shows the one for the UI language): no developer
content there. The `muscat` MCP server (`.mcp.json`, `muscat-pk mcp`) looks up components, design tokens and the SDK:
use it instead of guessing names or props.

## Commands

- `muscat-pk dev`: UI preview + backend with hot reload (`dev:ui` / `dev:back` for one side)
- `muscat-pk build`: validates `manifest.json`, builds `dist/` and the distributable ZIP

Tests:

- `cd py && ../.venv/bin/python -m pytest`
- `node --experimental-strip-types ui/lib/dictation.test.ts`

## Layout

```
ui/content.tsx       chat panel (toolbar)
ui/monitor.tsx       the same panel as a Program-page tab (program.monitor)
ui/lib/              conversation store (IndexedDB), voice dictation, UI texts by language (i18n.ts)
py/main.py           UI <-> backend handlers, running a request, logs
py/ai.py             the Claude conversation, tool calls, program draft
py/program.py        command catalog, Muscat REST API, program tree
py/dryrun.py         argument and expression checks
py/sdk_hints.py      command descriptions from the Program SDK signatures
py/reach.py          reach planning (numpy kinematics)
py/collision.py      spheres covering the collision meshes
py/models.py         kinematic model from the robot's URDF and joint ranges
py/amr.py            AMR maps and goals
py/host.py           hands the outcome to the Muscat screen when no panel is open
py/texts.py          the backend's own operator texts by language
py/config.py         configuration
py/eval/             regression cases run against a live model
testdata/models/     robot models for tests and evals (not shipped)
tools/log_stats.py   chat log summary
```

No per-robot code: the kinematic model comes from the URDF, link map and controller joint ranges Muscat already has;
collision spheres are computed once per URDF and cached in `models/`.

Operator-facing text is never written inline: the UI reads it from `ui/lib/i18n.ts` by `rb.language` (Korean, else
English), the backend from `py/texts.py` by the `lang` the panel sends with `chat/send`.

## Configuration

There is no settings screen. Later sources win: `py/config.py` defaults, `py/bundled.json` (ships in the package),
`config.json` (per robot), environment variables. Both JSON files are gitignored. `py/bundled.json` ends up in the
built ZIP, so a ZIP built with an API key in it must not be shared outside.

| key | env | default | meaning |
|---|---|---|---|
| `anthropic_api_key` | `ANTHROPIC_API_KEY` | — | this or `anthropic_base_url` is required |
| `anthropic_base_url` | `ANTHROPIC_BASE_URL` | — | Anthropic-compatible endpoint (proxy, local model) |
| `model` | — | `claude-opus-5-5` | |
| `thinking` | — | `off` | |
| `speed` | — | `standard` | `fast`: Opus 5.5 fast mode |
| `muscat_base_url` | `MUSCAT_API_BASE_URL` | `http://127.0.0.1:3000` | `muscat-pk dev` sets it from `MUSCAT_ROBOT_HOST` |
| `muscat_token` | `MUSCAT_ROBOT_TOKEN` | — | when the robot's login policy is on |
| `assets_base_url` | `MUSCAT_ASSETS_BASE_URL` | port 5177 on the Muscat API host | where the URDF and meshes are served |
| `joint_limits` | — | `{}` | `{component: [[lo, hi], ...]}` for a robot whose URDF `<limit>`s are placeholders |

## Logs

One line per request in `chat-YYYYMMDD.jsonl` (request, reply, draft, dry runs, token usage), kept 90 days. Folder:
`AI_PROGRAM_LOG_DIR`, else `RB_PLUGIN_DATA_DIR`, else `logs/`. `python tools/log_stats.py logs/` summarises how often
programs pass the dry run on the first try.

## Evaluation set (`py/eval`)

Regression cases built from real operator requests. Each case sends the request(s) to the live model through the same
validation and dry-run path as the plugin and checks the resulting program structure.

```bash
cd py && ../.venv/bin/python eval/run.py --runs 3          # all cases, 3 runs each
cd py && ../.venv/bin/python eval/run.py --only thread     # cases whose name contains "thread"
cd py && ../.venv/bin/python eval/run.py --set coverage    # one request per Program-page command
```

- Model: `EVAL_BASE_URL` / `EVAL_MODEL` / `EVAL_THINKING` (defaults: local Ollama, `gpt-oss:120b-cloud`, `off`).
- Fixtures in `py/eval/fixtures/`: `catalog*.json` is what the Program page sends on `context/set` (the installed plugin
  writes a copy to its log folder as `catalog.json`), `robot*.json` / `programs.json` come from the Muscat API,
  `thread_*.json` are programs taken from the chat logs.
- Results land in `py/eval/results/*.jsonl` (ignored by git) with every reply, draft and dry-run.
- Add a case whenever a chat log shows a wrong program: copy the operator's wording into `cases.py` and write a check
  for the structure that should have come out.

## UI rules

UI is built only from `@rainbow-robotics/plugin-ui/react`, styled with design-token Tailwind classes.

- Use plugin-ui components, never native form/control elements (<select>, <input>, <button>, <textarea>, <table>, <dialog>) or another UI library. Layout-only elements (<div>, <span>, <p>) are fine; prefer HStack/VStack for stacks.
- Before writing a component, call get_component_example (working usage) or get_component_props (its type). Names are exact; when one is not found, use the suggestion returned, not a native element.
- Colors and type come from tokens (bg-bg-*, text-fg-*, typo-*), not hex values or arbitrary Tailwind colors.

Native element → plugin-ui component:

- select / dropdown: RBSelectBox + Option (children)
- input type=text: RBTextInput (RBTextField for label + helper text)
- input type=number: RBSideNumberInput
- input type=range: RBSlider (RBMultiRangeInput for a range)
- input type=checkbox: RBCheckBox
- input type=radio: RBRadioButton / RBRadioBox
- toggle / switch: RBSwitch (RBSwitchField with a label)
- input type=date: RBDateInput / RBRangeDateInput
- textarea: RBTextArea
- button: RBLabelButton (text), RBIconButton (icon only)
- label: RBTextLabel
- table: RBTable + RBTableRow + RBTdColumn
- dialog / modal: RBDialog… / RBModal; rb.confirm() / rb.alert() / rb.prompt() for simple prompts
- tabs: RBTabs + RBTabsList + RBTabsTrigger + RBTabsContent
- tooltip (title=): RBTooltip
- hr: RBDivider
- loading spinner: RBSpinner

## Upgrading from an older kit

`muscat-pk update` bumps the kit, plugin-ui and preview-host and lists what the project must change.
The MCP tool `check_project` runs the same check (known old APIs + `tsc --noEmit`).

- After `muscat-pk update`, or when the UI fails to build or the preview says "no default export", call check_project and fix every item it lists. Call it again until it reports no issues.
- Each top-level ui/*.tsx is an entry and ends in `export default App`. The old `connect(App)` bootstrap and @rainbow-robotics/plugin-ui/connect are gone.
- vite.config.ts uses the muscat() preset (`plugins: [muscat()]` from @rainbow-robotics/muscat-plugin-kit/vite); keep any other plugins the project adds. A hand-written config drops the entry's default export from the build.
- rb.toast takes one object: rb.toast({ message, type }).
- Old components → new: Slider → RBSlider, Button → RBLabelButton, IconButton → RBIconButton, Text → a plain element or RBTextLabel, TextInput → RBTextInput / RBTextField, Switch → RBSwitch, Select → RBSelectBox. Their props differ (no event.detail) — call get_component_example for the new component before rewriting.
