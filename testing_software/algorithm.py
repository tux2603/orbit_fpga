from core import *
import numpy as np

PERCENT_ERROR_TOLERANCE = 0.01
ZERO_ERROR_TOLERANCE = 1e-9
INV_SQRT_MAGIC_NUM = 0x005BAD43 # Found through optimization and testing

def check_value(slice, expected, reg, description):
    result = slice.read_register(reg).value
    # If expected is 0, just check that we are within a small tolerance of 0 to avoid division by zero in percent error calculation
    if expected == 0:
        assert abs(result) < ZERO_ERROR_TOLERANCE, (
            f'{description} calculation is incorrect. Expected {expected}, got {result}')
    else:
        percent_error = abs(result - expected) / expected * 100
        assert percent_error < PERCENT_ERROR_TOLERANCE, (
            f'{description} calculation is incorrect. Expected {expected}, got {result}')


def inv_sqrt(slice: Slice, r_input: int, r_output: int):
    # Calculates the inverse square root of the value in r_input and stores it in r_output
    # Uses the Newton-Raphson method for inverse square root
    magic_num_ff = FakeFloat(signed_mantissa_bits=INV_SQRT_MAGIC_NUM & 0xFFFFFF, exponent=(INV_SQRT_MAGIC_NUM >> 24) & 0xFF)
    r_magic = slice.set_register(value=magic_num_ff)

    # Initial guess for the inverse square root
    e = np.int32(slice.read_register(r_input).exponent)
    m = slice.read_register(r_input).signed_mantissa_bits

    sub_term = ((e << 21) | ((m >> 1) & 0x1FFFFF))

    sub_term_ff = FakeFloat(signed_mantissa_bits=sub_term & 0xFFFFFF, exponent=(sub_term >> 24) & 0xFF)
    slice.set_register(r_output, value=sub_term_ff)

    # Subtract sub_term from the magic number
    slice.raw_sub(reg1=r_magic, reg2=r_output, dest=r_output)

    k = slice.read_register(r_output).raw_bits
    extend = 0xC0000000 if (k & 0x80000000) else 0x0
    raw_guess = extend | ((k >> 22) << 24) | 0x400000 | (k & 0x3FFFFF)
    guess_ff = FakeFloat(signed_mantissa_bits=raw_guess & 0xFFFFFF, exponent=(raw_guess >> 24) & 0xFF)
    slice.set_register(r_output, value=guess_ff)

    r_work = r_magic # Reuse the magic number register as a work register for calculations

    # Apply the approximation formula y = y * (1.5 - 0.5 * x * y * y) for 4 iterations
    for _ in range(2):
        slice.operate(a=r_input, b=FakeFloat(value=-0.5), dest=r_work) # -0.5 * x
        slice.operate(a=r_work, b=r_output, dest=r_work) # -0.5 * x * y
        slice.operate(a=r_work, b=r_output, c=FakeFloat(value=1.5), dest=r_work) # 1.5 - 0.5 * x * y * y
        slice.operate(a=r_work, b=r_output, dest=r_output) # y * (1.5 - 0.5 * x * y * y)

    slice.release_register(r_work)


def atan2(slice: Slice, r_y: int, r_x: int, r_output: int):
    # TODO: implement this correctly in hardware
    # Calculates the arctangent of y/x and stores it in r_output
    y_val = slice.read_register(r_y).value
    x_val = slice.read_register(r_x).value
    angle = np.arctan2(y_val, x_val)
    angle_ff = FakeFloat(value=angle)
    slice.set_register(r_output, value=angle_ff)


if __name__ == "__main__":
    slice = Slice()

    p0x, p0y, p0z = (FakeFloat(value=i) for i in (500e3, 500e3, 80e3))
    p1x, p1y, p1z = (FakeFloat(value=i) for i in (-600e3, 400e3, 0e3))
    tof = FakeFloat(value=500)
    mu = FakeFloat(value=3.5316e12)
    inv_mu = FakeFloat(value=1/mu.value)

    # Load the values
    r_p0x = slice.set_register(value=p0x)
    r_p0y = slice.set_register(value=p0y)
    r_p0z = slice.set_register(value=p0z)
    r_p1x = slice.set_register(value=p1x)
    r_p1y = slice.set_register(value=p1y)
    r_p1z = slice.set_register(value=p1z)
    r_tof = slice.set_register(value=tof)

    # Calculate the square of the p0 magnitude
    r_p0_squared = slice.reserve_register()
    slice.operate(a=r_p0x, b=r_p0x, dest=r_p0_squared)  # p0x^2
    slice.operate(a=r_p0y, b=r_p0y, c=r_p0_squared, dest=r_p0_squared)  # p0x^2 + p0y^2
    slice.operate(a=r_p0z, b=r_p0z, c=r_p0_squared, dest=r_p0_squared)  # p0x^2 + p0y^2 + p0z^2
    check_value(slice, p0x.value**2 + p0y.value**2 + p0z.value**2, r_p0_squared, 'p0 squared')

    # Get the inverse of p0 magnitude using the square root of the p0 squared value
    r_inv_p0_magnitude = slice.reserve_register()
    inv_sqrt(slice, r_p0_squared, r_inv_p0_magnitude)
    check_value(slice, 1 / (p0x.value**2 + p0y.value**2 + p0z.value**2)**0.5, r_inv_p0_magnitude, 'inv p0 magnitude')

    # Calculate the p0 magnitude
    r_p0_mag = slice.reserve_register()
    slice.operate(a=r_inv_p0_magnitude, b=r_p0_squared, dest=r_p0_mag)
    slice.release_register(r_p0_squared)
    check_value(slice, (p0x.value**2 + p0y.value**2 + p0z.value**2)**0.5, r_p0_mag, 'p0 magnitude')

    # Calculate the p0_hat vector (unit vector in the direction of p0)
    r_p0_hat_x = slice.reserve_register()
    r_p0_hat_y = slice.reserve_register()
    r_p0_hat_z = slice.reserve_register()
    slice.operate(a=r_inv_p0_magnitude, b=r_p0x, dest=r_p0_hat_x)  # p0x * inv_p0_mag
    slice.operate(a=r_inv_p0_magnitude, b=r_p0y, dest=r_p0_hat_y)  # p0y * inv_p0_mag
    slice.operate(a=r_inv_p0_magnitude, b=r_p0z, dest=r_p0_hat_z)  # p0z * inv_p0_mag
    slice.release_register(r_inv_p0_magnitude)
    slice.release_register(r_p0x)
    slice.release_register(r_p0y)
    slice.release_register(r_p0z)
    check_value(slice, p0x.value / (p0x.value**2 + p0y.value**2 + p0z.value**2)**0.5, r_p0_hat_x, 'p0_hat x')
    check_value(slice, p0y.value / (p0x.value**2 + p0y.value**2 + p0z.value**2)**0.5, r_p0_hat_y, 'p0_hat y')
    check_value(slice, p0z.value / (p0x.value**2 + p0y.value**2 + p0z.value**2)**0.5, r_p0_hat_z, 'p0_hat z')
    p0x_hat = slice.read_register(r_p0_hat_x).value
    p0y_hat = slice.read_register(r_p0_hat_y).value
    p0z_hat = slice.read_register(r_p0_hat_z).value


    # Calculate the square of the p1 magnitude
    r_p1_squared = slice.reserve_register()
    slice.operate(a=r_p1x, b=r_p1x, dest=r_p1_squared)  # p1x^2
    slice.operate(a=r_p1y, b=r_p1y, c=r_p1_squared, dest=r_p1_squared)  # p1x^2 + p1y^2
    slice.operate(a=r_p1z, b=r_p1z, c=r_p1_squared, dest=r_p1_squared)  # p1x^2 + p1y^2 + p1z^2
    check_value(slice, p1x.value**2 + p1y.value**2 + p1z.value**2, r_p1_squared, 'p1 squared')

    # Get the inverse of p1 magnitude using the square root of the p1 squared value
    r_inv_p1_magnitude = slice.reserve_register()
    inv_sqrt(slice, r_p1_squared, r_inv_p1_magnitude)
    check_value(slice, 1 / (p1x.value**2 + p1y.value**2 + p1z.value**2)**0.5, r_inv_p1_magnitude, 'inv p1 magnitude')

    # Calculate the p1 magnitude
    r_p1_mag = slice.reserve_register()
    slice.operate(a=r_inv_p1_magnitude, b=r_p1_squared, dest=r_p1_mag)
    slice.release_register(r_p1_squared)
    check_value(slice, (p1x.value**2 + p1y.value**2 + p1z.value**2)**0.5, r_p1_mag, 'p1 magnitude')

    # Calculate the p1_hat vector (unit vector in the direction of p1)
    r_p1_hat_x = slice.reserve_register()
    r_p1_hat_y = slice.reserve_register()
    r_p1_hat_z = slice.reserve_register()
    slice.operate(a=r_inv_p1_magnitude, b=r_p1x, dest=r_p1_hat_x)  # p1x * inv_p1_mag
    slice.operate(a=r_inv_p1_magnitude, b=r_p1y, dest=r_p1_hat_y)  # p1y * inv_p1_mag
    slice.operate(a=r_inv_p1_magnitude, b=r_p1z, dest=r_p1_hat_z)  # p1z * inv_p1_mag
    slice.release_register(r_inv_p1_magnitude)
    slice.release_register(r_p1x)
    slice.release_register(r_p1y)
    slice.release_register(r_p1z)
    check_value(slice, p1x.value / (p1x.value**2 + p1y.value**2 + p1z.value**2)**0.5, r_p1_hat_x, 'p1_hat x')
    check_value(slice, p1y.value / (p1x.value**2 + p1y.value**2 + p1z.value**2)**0.5, r_p1_hat_y, 'p1_hat y')
    check_value(slice, p1z.value / (p1x.value**2 + p1y.value**2 + p1z.value**2)**0.5, r_p1_hat_z, 'p1_hat z')
    p1x_hat = slice.read_register(r_p1_hat_x).value
    p1y_hat = slice.read_register(r_p1_hat_y).value
    p1z_hat = slice.read_register(r_p1_hat_z).value


    # Calculate the cross product of p0_hat and p1_hat to get the normal vector
    r_hx = slice.reserve_register()
    r_hy = slice.reserve_register()
    r_hz = slice.reserve_register()
    slice.operate(a=r_p0_hat_z, b=r_p1_hat_y, dest=r_hx)  # p0_hat_y * p1_hat_z
    slice.operate(a=r_p0_hat_y, b=r_p1_hat_z, c=r_hx, dest=r_hx, subtract_c=True)  # p0_hat_y * p1_hat_z - p0_hat_z * p1_hat_y
    slice.operate(a=r_p0_hat_x, b=r_p1_hat_z, dest=r_hy)  # p0_hat_z * p1_hat_x
    slice.operate(a=r_p0_hat_z, b=r_p1_hat_x, c=r_hy, dest=r_hy, subtract_c=True)  # p0_hat_z * p1_hat_x - p0_hat_x * p1_hat_z
    slice.operate(a=r_p0_hat_y, b=r_p1_hat_x, dest=r_hz)  # p0_hat_x * p1_hat_y
    slice.operate(a=r_p0_hat_x, b=r_p1_hat_y, c=r_hz, dest=r_hz, subtract_c=True)  # p0_hat_x * p1_hat_y - p0_hat_y * p1_hat_x
    check_value(slice, p0y_hat * p1z_hat - p0z_hat * p1y_hat, r_hx, 'h x')
    check_value(slice, p0z_hat * p1x_hat - p0x_hat * p1z_hat, r_hy, 'h y')
    check_value(slice, p0x_hat * p1y_hat - p0y_hat * p1x_hat, r_hz, 'h z')
    h_x = slice.read_register(r_hx).value
    h_y = slice.read_register(r_hy).value
    h_z = slice.read_register(r_hz).value

    # Calculate the square of the h magnitude
    r_h_squared = slice.reserve_register()
    slice.operate(a=r_hx, b=r_hx, dest=r_h_squared)  # h_x^2
    slice.operate(a=r_hy, b=r_hy, c=r_h_squared, dest=r_h_squared)  # h_x^2 + h_y^2
    slice.operate(a=r_hz, b=r_hz, c=r_h_squared, dest=r_h_squared)  # h_x^2 + h_y^2 + h_z^2
    check_value(slice, h_x**2 + h_y**2 + h_z**2, r_h_squared, 'h squared')

    # TODO: add a check to make sure that the magnitude is large enough to have a well-defined normal

    # Get the inverse of h magnitude using the square root of the h squared value
    r_inv_h_magnitude = slice.reserve_register()
    inv_sqrt(slice, r_h_squared, r_inv_h_magnitude)
    slice.release_register(r_h_squared)
    check_value(slice, 1 / (h_x**2 + h_y**2 + h_z**2)**0.5, r_inv_h_magnitude, 'inv h magnitude')

    # Get the h hat vector (unit vector in the direction of h)
    r_h_hat_x = slice.reserve_register()
    r_h_hat_y = slice.reserve_register()
    r_h_hat_z = slice.reserve_register()
    slice.operate(a=r_inv_h_magnitude, b=r_hx, dest=r_h_hat_x)  # h_x * inv_h_mag
    slice.operate(a=r_inv_h_magnitude, b=r_hy, dest=r_h_hat_y)  # h_y * inv_h_mag
    slice.operate(a=r_inv_h_magnitude, b=r_hz, dest=r_h_hat_z)  # h_z * inv_h_mag
    slice.release_register(r_inv_h_magnitude)
    slice.release_register(r_hx)
    slice.release_register(r_hy)
    slice.release_register(r_hz)
    check_value(slice, h_x / (h_x**2 + h_y**2 + h_z**2)**0.5, r_h_hat_x, 'h_hat x')
    check_value(slice, h_y / (h_x**2 + h_y**2 + h_z**2)**0.5, r_h_hat_y, 'h_hat y')
    check_value(slice, h_z / (h_x**2 + h_y**2 + h_z**2)**0.5, r_h_hat_z, 'h_hat z')
    h_hat_x = slice.read_register(r_h_hat_x).value
    h_hat_y = slice.read_register(r_h_hat_y).value
    h_hat_z = slice.read_register(r_h_hat_z).value


    # Find the axis to rotate around to bring the perifocal plane to the xy plane
    r_rx = slice.reserve_register()
    r_ry = slice.reserve_register()
    slice.operate(a=r_h_hat_y, b=FakeFloat(value=-1), dest=r_rx)  # -h_hat_y
    slice.operate(a=r_h_hat_x, b=FakeFloat(value=1), dest=r_ry)  # h_hat_x

    # Calculate the square of the r magnitude
    r_r_squared = slice.reserve_register()
    slice.operate(a=r_rx, b=r_rx, dest=r_r_squared)  # r_x^2
    slice.operate(a=r_ry, b=r_ry, c=r_r_squared, dest=r_r_squared)  # r_x^2 + r_y^2
    check_value(slice, (-h_hat_y)**2 + (h_hat_x)**2, r_r_squared, 'r squared')

    # Normalize the rotation axis vector
    r_inv_r_magnitude = slice.reserve_register()
    inv_sqrt(slice, r_r_squared, r_inv_r_magnitude)
    check_value(slice, 1 / ((-h_hat_y)**2 + (h_hat_x)**2)**0.5, r_inv_r_magnitude, 'inv r magnitude')

    r_r_hat_x = slice.reserve_register()
    r_r_hat_y = slice.reserve_register()
    slice.operate(a=r_inv_r_magnitude, b=r_rx, dest=r_r_hat_x)  # r_x * inv_r_mag
    slice.operate(a=r_inv_r_magnitude, b=r_ry, dest=r_r_hat_y)  # r_y * inv_r_mag
    slice.release_register(r_inv_r_magnitude)
    check_value(slice, (-h_hat_y) / ((-h_hat_y)**2 + (h_hat_x)**2)**0.5, r_r_hat_x, 'r_hat x')
    check_value(slice, (h_hat_x) / ((-h_hat_y)**2 + (h_hat_x)**2)**0.5, r_r_hat_y, 'r_hat y')
    r_hat_x = slice.read_register(r_r_hat_x).value
    r_hat_y = slice.read_register(r_r_hat_y).value


    # Calculate the longitude of the ascending node (LAN) using atan2(r_hat_y, r_hat_x)
    r_lan = slice.reserve_register()
    atan2(slice, r_r_hat_y, r_r_hat_x, r_lan)
    check_value(slice, np.arctan2(r_hat_y, r_hat_x), r_lan, 'LAN')


    # Calculate the sin and cosing of the inclination angle
    r_inc_sin = slice.reserve_register()
    r_inc_cos = slice.reserve_register()
    r_inc_v = slice.reserve_register() # v is 1 - cos(i)
    slice.operate(a=r_rx, b=r_r_hat_x, dest=r_inc_sin)  # rx * r_hatx
    slice.operate(a=r_ry, b=r_r_hat_y, c=r_inc_sin, dest=r_inc_sin)  # rx * r_hatx + ry * r_haty
    slice.operate(a=r_h_hat_z, b=FakeFloat(value=1), dest=r_inc_cos)  # h_hatz
    slice.operate(a=r_inc_cos, b=FakeFloat(value=-1), c=FakeFloat(value=1), dest=r_inc_v)  # 1 - cos_i
    slice.release_register(r_rx)
    slice.release_register(r_ry)
    check_value(slice, r_hat_x * (-h_hat_y) + r_hat_y * (h_hat_x), r_inc_sin, 'sin(i)')
    check_value(slice, h_hat_z, r_inc_cos, 'cos(i)')
    check_value(slice, 1 - h_hat_z, r_inc_v, '1 - cos(i)')

    # Flip the sign of the inclination if the sign of sin is negative
    sin_sign = -1 if slice.read_register(r_inc_sin).value < 0 else 1
    slice.operate(a=r_r_hat_x, b=FakeFloat(value=sin_sign), dest=r_r_hat_x)
    slice.operate(a=r_r_hat_y, b=FakeFloat(value=sin_sign), dest=r_r_hat_y)
    slice.operate(a=r_inc_sin, b=FakeFloat(value=sin_sign), dest=r_inc_sin)


    # Generate the terms for the rotation matrix to rotate the perifocal plane to the xy plane
    r_x_sin = slice.reserve_register()
    r_y_sin = slice.reserve_register()
    r_x_y_v = slice.reserve_register()
    r_x_squared = slice.reserve_register()
    r_y_squared = slice.reserve_register()
    r_x_squared_cos = slice.reserve_register()
    r_y_squared_cos = slice.reserve_register()
    r_diag_x = slice.reserve_register()
    r_diag_y = slice.reserve_register()
    slice.operate(a=r_r_hat_x, b=r_inc_sin, dest=r_x_sin)  # r_hatx * sin(i)
    slice.operate(a=r_r_hat_y, b=r_inc_sin, dest=r_y_sin)  # r_haty * sin(i)
    slice.operate(a=r_r_hat_x, b=r_r_hat_y, dest=r_x_y_v)  # r_hatx * r_haty
    slice.operate(a=r_x_y_v, b=r_inc_v, dest=r_x_y_v)  # r_hatx * r_haty * (1 - cos(i))
    slice.operate(a=r_r_hat_x, b=r_r_hat_x, dest=r_x_squared)  # r_hatx^2
    slice.operate(a=r_r_hat_y, b=r_r_hat_y, dest=r_y_squared)  # r_haty^2
    slice.operate(a=r_x_squared, b=r_inc_cos, dest=r_x_squared_cos)  # r_hatx^2 * cos(i)
    slice.operate(a=r_y_squared, b=r_inc_cos, dest=r_y_squared_cos)  # r_haty^2 * cos(i)
    slice.operate(a=r_x_squared, b=FakeFloat(value=1), c=r_y_squared_cos, dest=r_diag_x)  # r_hatx^2 + r_haty^2 * cos(i)
    slice.operate(a=r_y_squared, b=FakeFloat(value=1), c=r_x_squared_cos, dest=r_diag_y)  # r_haty^2 + r_hatx^2 * cos(i)
    slice.release_register(r_r_hat_x)
    slice.release_register(r_r_hat_y)
    slice.release_register(r_inc_sin)
    slice.release_register(r_inc_cos)
    slice.release_register(r_inc_v)
    slice.release_register(r_x_squared)
    slice.release_register(r_y_squared)
    slice.release_register(r_x_squared_cos)
    slice.release_register(r_y_squared_cos)
    check_value(slice, r_hat_x * sin_sign * sin_sign, r_x_sin, 'r_hat_x * sin(i)')
    check_value(slice, r_hat_y * sin_sign * sin_sign, r_y_sin, 'r_hat_y * sin(i)')
    check_value(slice, r_hat_x * r_hat_y * (1 - h_hat_z), r_x_y_v, 'r_hat_x * r_hat_y * (1 - cos(i))')
    check_value(slice, r_hat_x**2 + r_hat_y**2 * h_hat_z, r_diag_x, 'r_hat_x^2 + r_hat_y^2 * cos(i)')
    check_value(slice, r_hat_y**2 + r_hat_x**2 * h_hat_z, r_diag_y, 'r_hat_y^2 + r_hat_x^2 * cos(i)')
    xs = slice.read_register(r_x_sin).value
    ys = slice.read_register(r_y_sin).value
    xyv = slice.read_register(r_x_y_v).value
    diag_x = slice.read_register(r_diag_x).value
    diag_y = slice.read_register(r_diag_y).value


    # Rotate the p0_hat and p1_hat vectors to the xy plane using the rotation matrix
    r_p0p_hat_x = slice.reserve_register()
    r_p0p_hat_y = slice.reserve_register()
    r_p1p_hat_x = slice.reserve_register()
    r_p1p_hat_y = slice.reserve_register()
    slice.operate(a=r_diag_x, b=r_p0_hat_x, dest=r_p0p_hat_x)  # diag_x * p0_hat_x
    slice.operate(a=r_x_y_v, b=r_p0_hat_y, c=r_p0p_hat_x, dest=r_p0p_hat_x)  # diag_x * p0_hat + r_hat_x * xyv
    slice.operate(a=r_y_sin, b=r_p0_hat_z, c=r_p0p_hat_x, dest=r_p0p_hat_x)  # diag_x * p0_hat + r_hat_x * xyv + ys * p0_hat_z
    slice.operate(a=r_x_sin, b=r_p0_hat_z, dest=r_p0p_hat_y) # xs * p0_hat_z
    slice.operate(a=r_diag_y, b=r_p0_hat_y, c=r_p0p_hat_y, dest=r_p0p_hat_y, subtract_c=True) # diag_y * p0_hat_y - xs * p0_hat_z
    slice.operate(a=r_x_y_v, b=r_p0_hat_x, c=r_p0p_hat_y, dest=r_p0p_hat_y) # diag_y * p0_hat_y + xs * p0_hat_z - xyv * p0_hat_x
    slice.operate(a=r_diag_x, b=r_p1_hat_x, dest=r_p1p_hat_x)  # diag_x * p1_hat_x
    slice.operate(a=r_x_y_v, b=r_p1_hat_y, c=r_p1p_hat_x, dest=r_p1p_hat_x)  # diag_x * p1_hat + r_hat_x * xyv
    slice.operate(a=r_y_sin, b=r_p1_hat_z, c=r_p1p_hat_x, dest=r_p1p_hat_x)  # diag_x * p1_hat + r_hat_x * xyv + ys * p1_hat_z
    slice.operate(a=r_x_sin, b=r_p1_hat_z, dest=r_p1p_hat_y) # xs * p1_hat_z
    slice.operate(a=r_diag_y, b=r_p1_hat_y, c=r_p1p_hat_y, dest=r_p1p_hat_y, subtract_c=True) # diag_y * p1_hat_y - xs * p1_hat_z
    slice.operate(a=r_x_y_v, b=r_p1_hat_x, c=r_p1p_hat_y, dest=r_p1p_hat_y) # diag_y * p1_hat_y + xs * p1_hat_z - xyv * p1_hat_x
    slice.release_register(r_p0_hat_x)
    slice.release_register(r_p0_hat_y)
    slice.release_register(r_p0_hat_z)
    slice.release_register(r_p1_hat_x)
    slice.release_register(r_p1_hat_y)
    slice.release_register(r_p1_hat_z)
    print(f'xs: {xs}, ys: {ys}, xyv: {xyv}, diag_x: {diag_x}, diag_y: {diag_y}')
    print(f'p0_hat: ({p0x_hat}, {p0y_hat}, {p0z_hat}), p1_hat: ({p1x_hat}, {p1y_hat}, {p1z_hat})')
    check_value(slice, diag_x * p0x_hat + xyv    * p0y_hat + ys * p0z_hat, r_p0p_hat_x, 'p0p_hat x')
    check_value(slice, xyv    * p0x_hat + diag_y * p0y_hat - xs * p0z_hat, r_p0p_hat_y, 'p0p_hat y')
    check_value(slice, diag_x * p1x_hat + xyv    * p1y_hat + ys * p1z_hat, r_p1p_hat_x, 'p1p_hat x')
    check_value(slice, xyv    * p1x_hat + diag_y * p1y_hat - xs * p1z_hat, r_p1p_hat_y, 'p1p_hat y')
    p0px_hat = slice.read_register(r_p0p_hat_x).value
    p0py_hat = slice.read_register(r_p0p_hat_y).value
    p1px_hat = slice.read_register(r_p1p_hat_x).value
    p1py_hat = slice.read_register(r_p1p_hat_y).value
