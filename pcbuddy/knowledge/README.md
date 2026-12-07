# PCBuddy PCB design knowledge

Short, citable layout and design rules that the agent reads through the
`lookup_guideline` tool.  One file per topic.  The text is written in our own
words; sources are named, never quoted.

## Rule format

```
- **id** topic-short-name: the rule, one or two sentences.
  - why: the physical reason.
  - exception: when the rule does not apply (optional).
  - source: where the claim comes from (book chapter, application note, fab page).
  - check: how to verify it on a design, or "advice" when it cannot be measured.
```

- ids are unique across all files.
- A numeric threshold appears only when its source supports it.  Anything we
  could not support is stated as advice without a number.
- Fab figures (jlcpcb) change over time; re-verify them before shipping a board.

## Where the files are found at runtime

`PCBUDDY_KNOWLEDGE_DIR`, if set; otherwise `<stock data>/pcbuddy/knowledge`
(where `install` puts them); otherwise the source tree copy beside this file.
