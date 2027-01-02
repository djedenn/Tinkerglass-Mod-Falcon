# Security and Safety Policy

Falcon for Tinkerglass runs as a receiver mod on DJI Goggles 3 (`zv902`, firmware
`01.00.1600`). Security reports and physical device safety reports are both welcome.

## Supported Versions

Fixes target the `main` branch. Alpha snapshots and older tags may not receive backports.

## Reporting a Vulnerability

- For exploitable software issues, use GitHub private vulnerability reporting on
  `https://github.com/djedenn/tinkerglass-mod-falcon` (Security tab, "Report a
  vulnerability").
- If private reporting is unavailable, open a minimal issue asking for a private contact
  channel. Do not include exploit code, keys, personal captures or device dumps in a public
  issue.
- Include the component (transport, `falcon_core`, video/HAL path, GUI lease, manifest/build),
  commit or version, impact, reproduction steps and a proposed fix if you have one.
- Do not test against goggles you do not own or lack permission to test.

## Software Security Scope

In scope:

- Parsing of untrusted or corrupted input: SBI sub-blocks, RS recovery, H.265 access-unit
  assembly, TLM2 and MSP DisplayPort payloads, `.flc` captures and `tcp_bridge` frames.
- `falcon_rx` argument/config handling, file paths in `$TG_RUN_DIR`, log rotation and status
  output.
- `tcp_bridge` listener behavior (`-p`, `-A`, `-1`), including bounds and partial-read handling.
- Manifest integrity: Schema 3 fields, generated `gen/tg_falcon_contract.h`, declared source
  list, library allowlist (`dl`, `m`, libc) and absence of `TEXTREL`.
- Secret or personal data leakage in logs, captures or issue reports.

Out of scope for this repository: vulnerabilities in the tinkerglass platform, the goggles'
stock firmware, `dji_glasses` or `core.display` services, or upstream `falcon-link` issues
that are not caused by this mod's integration. Report those to their respective projects; if
this mod's integration makes the issue worse, report it here too.

The Falcon RF link is intentionally unencrypted and unauthenticated. Lack of air-link
encryption is a documented design choice, not a vulnerability.

## Physical Device Safety Rules

Treat these as mandatory invariants:

- **Zero `dji_glasses` hooks.** Do not add hooks, constructors or injections into stock goggle
  services. The mod stays a non-invasive Schema 3 binary launched from the mods menu, following
  `tinkerglass-mod-pcdisplay`.
- **`core.display` GUI lease must always release.** The lease on
  `$TG_RUN_ROOT/display/gui_hide` must be released on normal exit, Back and crash so the stock
  UI is restored. Never add an exit path that can leave the display hidden.
- **RAM-only testing.** Use `pnpm tg dev push falcon analog --preview` during development (from a
  Tinkerglass checkout; no directory path). NEVER touch `/system`
  or `/vendor`, never remount them read-write and never disable `dm-verity`. Do not install
  persistently until the RAM-only workflow and GUI-release path are verified.
- **No flashing or persistent installs in automated sessions.** Build and pack operations stay
  offline. Device runs only happen with explicit user presence at attached goggles.
- **Respect manifest and ELF limits.** Link only `libdl.so`, `libm.so` and `libc.so`; no
  `TEXTREL`; stay well under the 3 MiB limit. Do not bypass tinkerglass Schema 3 validation.
- **Protocol integrity.** Never fork `falcon-link` locally. Sync it from `falcon-fpv` with
  `scripts/sync_falcon_libs.sh` and commit `FALCON_PIN.txt`; protocol changes start upstream.

See [README.md](README.md) and [AGENTS.md](AGENTS.md) for the full safety and architecture
notes.

## Disclosure

We aim to acknowledge reports within a reasonable time, agree on a fix and disclosure window,
and credit the reporter unless anonymity is preferred. Please avoid public disclosure of
exploitable issues until a fix is available or a disclosure date is agreed.
