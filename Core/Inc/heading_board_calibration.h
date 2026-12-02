/* Measured board-specific coefficients. Regenerate for another board/mount. */
#ifndef HEADING_BOARD_CALIBRATION_H
#define HEADING_BOARD_CALIBRATION_H
#define HEADING_CALIBRATION_ID "667be4bcf21f"
static const float heading_mag_bias[3] = {1.6091102507e+02f, -1.6496828287e+02f, -3.1526468341e+02f};
static const float heading_mag_matrix[3][3] = {
    {1.2229283480e-03f, 2.4494142077e-05f, 1.1772956654e-05f},
    {2.4494142077e-05f, 1.2585635525e-03f, -1.0518964388e-05f},
    {1.1772956654e-05f, -1.0518964388e-05f, 1.2226072008e-03f}
};
#endif
