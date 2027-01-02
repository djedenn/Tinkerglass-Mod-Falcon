## Summary

- What changed and why (one or two concrete sentences).

## Changes

-

## Testing

Commands run and their results (copy exact commands and outcomes):

```text
tests/run_host_tests.sh <golden.flc>   -> not run / pass / fail
pnpm tg dev pack --dir="..."              -> not run / pass / fail
```

Verification state (check every level actually exercised):

- [ ] Host tests with `-DTG_HOST`
- [ ] Offline ARM64 `pnpm tg dev pack` (Schema 3 manifest and ELF checks)
- [ ] RAM-only run on goggles (`pnpm tg dev push falcon analog --preview`)
- [ ] Persistent install on goggles (only after RAM-only verification)

Device details (goggles model, firmware, capture/transport used):

<!-- Describe the device used, or state "offline only, no hardware run". -->

## Safety Checklist

- [ ] Zero `dji_glasses` hooks or constructors were added.
- [ ] `core.display` GUI lease still releases on normal exit, Back and crash.
- [ ] No path writes or remounts `/system` or `/vendor`, and `dm-verity` is untouched.
- [ ] Links only `libdl.so`, `libm.so` and `libc.so`; no `TEXTREL`; binary stays well under 3 MiB.
- [ ] `third_party/falcon-link/` was synced only through `scripts/sync_falcon_libs.sh`; `FALCON_PIN.txt` is updated with copied sources (wire changes start in `falcon-fpv`).
- [ ] `gen/tg_falcon_contract.h` is regenerated from `contract.json` rather than hand-edited.
- [ ] No build artifacts, `out/`, `build/`, `*.zip`, secrets or personal captures are included.

## AI Assistance Disclosure

- [ ] This pull request includes AI-assisted or AI-generated work, and I have reviewed it and verified every claim against code, host tests, pack output or device logs.
- [ ] This pull request contains no AI-generated work.

## Documentation

- [ ] Docs (`README.md`, `AGENTS.md`, `THIRD_PARTY_NOTICES.md`) updated where behavior, commands or credits changed, with all relative links checked.
