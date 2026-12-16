.section .rodata
.balign 4
.global tone_bin, tone_end, mus_ap_bin, mus_ap_end, loud_ap_bin, loud_ap_end, loud_ff_bin, loud_ff_end
tone_bin: .incbin "../../../bench_results/airplay_opt_2026-12-16/vectors/tone.bin"
tone_end:
.balign 4
mus_ap_bin: .incbin "../../../bench_results/airplay_opt_2026-12-16/vectors/mus_ap.bin"
mus_ap_end:
.balign 4
loud_ap_bin: .incbin "../../../bench_results/airplay_opt_2026-12-16/vectors/loud_ap.bin"
loud_ap_end:
.balign 4
loud_ff_bin: .incbin "../../../bench_results/airplay_opt_2026-12-16/vectors/loud_ff.bin"
loud_ff_end:
