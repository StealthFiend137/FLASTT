# FLASTT: instructions for Claude

FLASTT turns a TT gear motor, an AS5600 encoder and a TB6612FNG driver into a closed-loop servo on a Raspberry Pi Pico (RP2040). It is written in C with the Pico SDK, and has a C# (.NET, WPF) control application.

**The wiki is the source of truth.** Its local copy is `../FLASTT.wiki`, and it must be added to the session. Where the wiki and your memory notes disagree, the wiki wins.

## Hard rules

1. **Never commit or push without the owner's explicit approval.** Show the diff first, then ask about that specific commit or push, every time. An earlier yes does not cover a later commit. This applies to this repository and to the wiki.
2. **Never merge a pull request.** The owner merges.
3. **Do not reopen agreed decisions** unless the owner asks. Before proposing a change, check whether the wiki already decided it or rejected it.
4. **Do not call the virtual servo an "emulator".** See the Glossary page for why, and for other terms to avoid.

## How we work

- **This is a learning project.** The owner is learning PID control and Pico programming. They are an experienced C# developer, new to the Pico, and rusty with embedded C.
- **Claude writes, the owner reviews.** Each step teaches one idea. Explain new ideas as they come up, and link to the relevant datasheet section.
- **Point out conflicts with the learning goal.** If a request or a proposal would make a step harder to learn from, say so before acting on it.
- **Keep changes small.** Each step is one pull request of about 200 lines or fewer. Write no code beyond the current step.
- **Follow the wiki pages** Coding Standards, Review Workflow and Architecture.

## Starting a session

1. Read the *Current work* section of the Milestones page, to find the step to work on.
2. Read the Learning Log, so you build on what the owner already knows.
3. Read the wiki pages that the step depends on.
4. Confirm the step and its plan with the owner before writing code.

One session covers one step. Never hand over in the middle of a step.

## Ending a session

1. Show the diff, and commit or push only with approval, as in rule 1.
2. Update the *Current work* section of the Milestones page: tick the step, and link its pull request.
3. Draft the step's Learning Log entry, and ask the owner to correct it. Only the owner says what they understood.
