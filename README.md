# FLASTT

FLASTT turns a TT gear motor, an AS5600 magnetic encoder and a TB6612FNG motor driver into a closed-loop servo, run by a Raspberry Pi Pico (RP2040). The firmware is written in C with the Pico SDK. A Windows control application, in C# and WPF, comes later.

It is a learning project: each change is small and teaches one idea, from blinking an LED to PID control.

**Status:** just started. Nothing works yet.

## Documentation

The [wiki](https://github.com/StealthFiend137/FLASTT/wiki) holds the plan, the decisions and the reasons for them. Start with Milestones.

## Line endings on Windows

Every text file is stored with LF line endings, as set in `.gitattributes`. This overrides Git for Windows' default `core.autocrlf=true`, which would otherwise check files out with CRLF. Without it, files would differ byte for byte between Windows and the Linux machines that run CI, and the formatting check would fail on line endings alone.

Editors on Windows, including VS Code and Visual Studio, keep LF files as LF, so nothing else needs setting up.

## Licence

MIT. See [LICENSE](LICENSE).
