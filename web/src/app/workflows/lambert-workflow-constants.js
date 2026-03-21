/** String ids for Lambert / porkchop workflow plot modes (Plotly payload + `<select>` values). */
export const TRANSFER_PLOT_VIEWS = Object.freeze({
  C3_GRADIENT: "c3_gradient",
  C3_HEATMAP_TOF: "c3_heatmap_tof_contours",
  C3_CONTOURS_TOF: "c3_contours_tof_contours",
  C3_CONTOURS_VINF: "c3_contours_vinf_contours",
});

/** Default C3 contour spacing for line/filled C3 plots on the porkchop. */
export const PORKCHOP_LEVELS = Object.freeze({
  c3: Object.freeze({ start: 0, end: 45, size: 45 / 29 }),
});

export const TOF_MARGIN_FRAC = 0.05;
export const VINF_MARGIN_FRAC = 0.05;
export const N_TOF_LEVELS = 5;
export const N_VINF_LEVELS = 5;

/** Flatpickr / manual range inputs: `"start to end"` */
export const RANGE_DELIMITER = " to ";
