# Channel links: plan

*Status: built 2026-12-22 in firmware and Console, not yet tested on hardware. The DSPi-Link step is still to do. "Today" describes the behaviour before this work.*

## Goal

A link makes a set of channels share chosen settings. Change one channel and the others follow, whichever control made the change.

## Today

- Console links adjacent input pairs only (1/2, 3/4, 5/6, 7/8), for EQ and trim. The link lives in the Mac app, so a knob, remote or phone that changes one side leaves the other behind.
- Outputs have no link except the limiter's groups 1 to 4, which the firmware enforces.
- Copy and Paste Parameters makes a one-off copy.

## What a link is

A link has a name, two or more channels, and the settings those channels share. It covers inputs or outputs, never both. The first channel picked decides which, so the user never chooses a type.

| Setting | On | Behaviour | On by default |
|---|---|---|---|
| EQ | Inputs, outputs | Identical. All bands, or chosen bands | Yes |
| Crossover | Outputs | Identical | Yes |
| Trim or gain | Inputs, outputs | Moves together and keeps differences, or identical | Yes, together |
| Mute | Outputs | Identical | Yes |
| Delay | Outputs | Moves together and keeps differences, or identical | No |

A channel can be in several links, but each setting on it (each band, for EQ) belongs to one link only. Console shows a clash in the picker and offers to move the setting to the new link.

### Rules

1. **Making a link.** Identical settings that differ are reconciled first. Console asks which channel to keep, as it does today. Matching channels link with no prompt.
2. **Limits.** Settings that move together stop when the first channel reaches its limit, so differences are never lost. The limits are -60 to +24 dB for trim, -60 to +12 dB for gain, and 0 to the board's longest delay.
3. **One channel only.** Option-drag changes one channel's gain or delay and so sets a new difference. To make an EQ band independent, right-click it and choose **Unlink This Band**.
4. **Unlinking.** Every channel keeps its current values.
5. **Loading.** A preset or backup loads its stored values as they are. The device never rewrites them to satisfy a link. If identical settings disagree, Console marks the link **Doesn't match** and offers **Match**.

## Use cases

| Use | Link |
|---|---|
| Stereo source EQ | IN1 and IN2: EQ, trim |
| Active two-way speakers | Both woofers in one link, both tweeters in another: EQ, crossover, gain, mute |
| Room EQ per speaker with shared voicing | Left and right: EQ bands 1 to 3 only |
| Several subwoofers | All subs: crossover, gain and mute, each sub keeping its level and own EQ |
| One level control for everything | All outputs: gain only, alongside the pair links that hold EQ |
| Zones | Each zone's outputs: gain, mute |
| Moving an aligned speaker | Its drivers: delay, keeping their differences |

The "one level control" case works only if gain is off in the pair links, because of the one-link rule.

## In Console

- **Channel page.** One link control above the graph on the left, replacing the **Filter Response** title and today's **Link 1/2** pill. It is a link icon, one word and a small chevron: **Linked** with a blue icon, or **Link** in grey. Text size and weight match the device picker at the other end of the row, with no outline and a fill only on hover or while open. It names no channels, because the sidebar shows the selected channel and highlights the linked ones. Hovering lists them. Clicking opens the link, or on an unlinked channel offers the stereo partner or a choice of channels.
- **Overview and popped-out graph.** The overview has no selected channel, so it keeps the **Filter Response** title. While the graph is popped out, the button that closes the pop-out stays at the far left with the link control beside it.
- **Link popover.** Name, channel checklist (the one Control Surfaces uses), and a row per setting. Gain and delay have a **Keep differences** switch, and EQ has a band picker.
- **Sidebar.** No link icons, because the level meters need the space. Hovering or opening a channel highlights the ones linked with it.
- **Graph.** Opening a linked channel shows the others' curves, dashed and dimmed, with no label on the graph.
- **Limiter.** Its groups stay as they are, because they also share gain reduction and are saved with the output configuration. The popover shows a **Limiter** row that sets the existing group.

## With Control Surfaces

A control on any linked channel moves the whole link, so no group picker is needed.

### Channel list

Channels that share the setting an action changes appear as one row in the channel list, with the link's name and its channels beneath, such as **Woofers** over "Woofer L, Woofer R". Other channels keep their own rows.

- **It depends on the action.** If a link shares EQ but not gain, an EQ action shows one row and a gain action shows two. For a band action it depends on that band, so an unlinked band shows separate rows.
- **Ticking a linked row saves every channel in it.** Links belong to the preset and controls belong to the device. After unlinking, or in a preset without that link, the control still works on all of them and the row splits into separately ticked ones.
- **Older assignments.** If a control lists only some of a link's channels, the row still shows as ticked, because the control moves them all. The stored list changes only when the user edits it.
- **Limiter.** Outputs in a limiter group appear as one row for the settings the group shares.
- **Where.** Every place that uses the channel list: controls, IR commands, macro steps and display pages. The summary on a card uses the link's name too.

### Moving a link

- **Once only.** A control that lists several members of a link must move it once. The fan-out applies its own targets first, then follows links only to channels it does not list.
- **Exact levels on a link that keeps differences.** A pot already moves the average of its channels and keeps their offsets. **Set** gives every channel the same value today, which would erase the differences, so for linked channels it moves the average instead.
- **Match** sets the listed channels equal and so replaces their differences. Console hides it when the only row ticked is one link.

## Firmware

- **Enforced on the device**, so Console, phones, DSPi Link, UART, I2C, knobs and remotes all behave the same.
- **State.** 12 links of 24 bytes: channels (u16), settings (u8), keep-differences flags (u8), EQ band mask (u16), reserved (u16), name (16). 12 allows all 8 stereo pairs on RP2350 plus 4 wider links.
- **Saved with the preset**, beside the values it governs. A device-level link could contradict the preset being loaded, for example one with different room EQ on each side, and the device would then have to overwrite the preset or hold a link that is not true. Appended to the slot (V46) and the bulk format (V39). A V44 RP2350 slot was 6,604 of 8,192 bytes, so it fits.
- **RAM.** 288 bytes live, plus 288 in the notification shadow, on each board. Measured growth is 764 bytes on RP2040 and 760 on RP2350.
- **Commands.** A new LINK page (0x0E): read or write one link, and set one member's gain or delay without moving the rest. Writes that claim a setting another link holds are refused.
- **Where it hooks in.** EQ and crossover follow in the main-loop band apply, so one write updates every member without using the single pending slot again. Gain, mute, delay and trim follow in their handlers.
- **Notifications.** Every changed member is notified under a firmware source tag, because hosts may ignore echoes of their own writes.
- **Slot alignment** is untouched. Linked delay changes the same per-output delay lines the user already sets, for all members in one recompute.

## Upgrading

- An older preset gets an IN1 and IN2 link (EQ and trim) if those two inputs are identical, and no link otherwise. New presets start with that link, as Console does today.
- Console moves its stored links for the other pairs into the current preset once, then drops its own mirroring code.
- A knob set to IN1 alone will now move IN2 as well. This needs a release note.

## Not in the first version

A list of every link (links are made and edited from the channel page), matrix routing and polarity, effect settings, mirrored left/right routing, and links between inputs and outputs.

## Order of work

1. Firmware: link table, commands, follow logic, preset and bulk formats, host tests.
2. Control Surfaces: single-move rule, **Set** on linked channels, and tests.
3. Console: model, popover, link control, sidebar highlight, graph, upgrade step.
4. Console: limiter row, linked rows in the Control Surfaces channel list, README.
5. DSPi-Link: command registry and permission table.

Firmware and Console ship together.

## To check on hardware

- Dragging a band linked across 8 outputs on RP2040: main-loop time and clicks.
- Notification overflow. The ring holds 32 entries, and clearing 10 bands on 8 linked outputs makes 80.
- Preset upgrade from a released version.
