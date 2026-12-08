<p align="center">
  <img src="docs/pcbuddy-logo.svg" alt="PCBuddy logo" width="96">
</p>

<h1 align="center">PCBuddy</h1>

<p align="center">KiCad with an AI agent built in.</p>

<p align="center">
  <a href="https://pcbuddy.ai">Website</a> ·
  <a href="https://github.com/PenEngineering/Trace-AI/releases">Download</a>
</p>

PCBuddy is an independent fork of [KiCad](https://www.kicad.org/) with an agent that works on your schematic and PCB. You can keep or undo each change it makes. Use your own model key, or hosted models with a paid plan.

## What it does

- Edits schematics and boards: placement, routing, review, or a small board from an idea.
- Three modes: Plan, Manual and Auto.
- Lists every change for Keep or Undo, and checks its work with DRC.
- Works with Claude and DeepSeek models; you pick one for each chat.
- Keeps API keys in the system keychain, never in project files.
- Follows project rules, including which model providers a project may use.

## Your files

Same file formats, libraries and shortcuts as KiCad.

## Building

PCBuddy builds the same way as KiCad: see the [KiCad build docs](https://dev-docs.kicad.org/en/build/).

## License

GPLv3, see [LICENSE](LICENSE). PCBuddy is not affiliated with or endorsed by the KiCad project.
