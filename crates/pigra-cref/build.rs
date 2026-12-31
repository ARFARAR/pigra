// SPDX-License-Identifier: GPL-2.0-only
fn main() {
    cc::Build::new()
        .files([
            "cref/crtc_scanout.c",
            "cref/hevc_pure.c",
            "cref/hdmi_audio_cec.c",
            "cref/hdmi_phy.c",
            "cref/hvs_colour.c",
            "cref/hvs_plane_dlist.c",
            "cref/hvs_scaling.c",
            "cref/iommu_map.c",
            "cref/iommu_pt.c",
            "cref/pv_fifo.c",
            "cref/pv_timing.c",
            "cref/v3d_clean_timeout.c",
            "cref/v3d_irq.c",
            "cref/v3d_submit_skeleton.c",
        ])
        .include("cref")
        .flag_if_supported("-Wall")
        .flag_if_supported("-Wextra")
        // The kernel builds C at -O2 with -mgeneral-regs-only (Linux 7.4 Makefile and
        // arch/arm64/Makefile), so timings of this library are not those of a module.
        .opt_level(3)
        .compile("pigra_cref");

    println!("cargo:rerun-if-changed=cref/crtc_scanout.c");
    println!("cargo:rerun-if-changed=cref/hevc_pure.c");
    println!("cargo:rerun-if-changed=cref/hdmi_audio_cec.c");
    println!("cargo:rerun-if-changed=cref/hdmi_phy.c");
    println!("cargo:rerun-if-changed=cref/hvs_colour.c");
    println!("cargo:rerun-if-changed=cref/hvs_plane_dlist.c");
    println!("cargo:rerun-if-changed=cref/hvs_scaling.c");
    println!("cargo:rerun-if-changed=cref/iommu_map.c");
    println!("cargo:rerun-if-changed=cref/iommu_pt.c");
    println!("cargo:rerun-if-changed=cref/pv_fifo.c");
    println!("cargo:rerun-if-changed=cref/pv_timing.c");
    println!("cargo:rerun-if-changed=cref/v3d_clean_timeout.c");
    println!("cargo:rerun-if-changed=cref/v3d_irq.c");
    println!("cargo:rerun-if-changed=cref/v3d_submit_skeleton.c");
    println!("cargo:rerun-if-changed=cref/v4l2_subset.h");
}
