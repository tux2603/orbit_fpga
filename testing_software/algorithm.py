import numpy as np
import quaternion
from core import *

PERCENT_ERROR_TOLERANCE = 0.05
ZERO_ERROR_TOLERANCE = 1e-9

MU_KERBIN = 3.5316e12

INV_SQRT_MAGIC_NUM = 0x005BAD43 # Found through optimization and testing

ATAN2_C1 = FakeFloat(value=0.9998663294577195)
ATAN2_C3 = FakeFloat(value=-0.3303047854156171)
ATAN2_C5 = FakeFloat(value=0.1801592942949499)
ATAN2_C7 = FakeFloat(value=-0.0851563503466237)
ATAN2_C9 = FakeFloat(value=0.0208451139478195)

SIN_C1 = FakeFloat(value=-0.16666659550)
SIN_C2 = FakeFloat(value=0.0083330662460)
SIN_C3 = FakeFloat(value=-0.00019809602898)
SIN_C4 = FakeFloat(value=0.0000026057806297)

FF_ONE = FakeFloat(value=1.0)
FF_TWO = FakeFloat(value=2.0)
FF_HALF = FakeFloat(value=0.5)
FF_TWO_THIRDS = FakeFloat(value=2.0/3.0)
FF_THREE_HALVES = FakeFloat(value=3.0/2.0)
FF_101_PERCENT = FakeFloat(value=1.01)
FF_NEG_PI = FakeFloat(value=-np.pi)
FF_TWO_PI = FakeFloat(value=2*np.pi)
FF_PI = FakeFloat(value=np.pi)
FF_NEG_HALF_PI = FakeFloat(value=-np.pi/2)
FF_HALF_PI = FakeFloat(value=np.pi/2)
FF_32_17THS = FakeFloat(value=32/17)
FF_46_17THS = FakeFloat(value=48/17)

FF_MU = FakeFloat(value=MU_KERBIN)
FF_TWO_MU = FakeFloat(value=2*MU_KERBIN)
FF_INV_MU = FakeFloat(value=1/MU_KERBIN)
FF_HALF_MU = FakeFloat(value=MU_KERBIN/2)

FF_ITR_TOL = FakeFloat(value=1e-6)
FF_NEG_ITR_TOL = FakeFloat(value=-1e6)

def check_value(slice, expected, reg, description):
    result = float(reg.value)
    # If expected is 0, just check that we are within a small tolerance of 0 to avoid division by zero in percent error calculation
    if expected == 0:
        assert abs(result) < ZERO_ERROR_TOLERANCE, (
            f'{description} calculation is incorrect. Expected {expected}, got {result}')
    else:
        percent_error = abs(result - expected) / abs(expected) * 100
        assert percent_error < PERCENT_ERROR_TOLERANCE, (
            f'{description} calculation is incorrect. Expected {expected}, got {result}')


# ~10 cycles?
def inv_sqrt(slice: Slice, r_input: Register, r_output: Register):
    # Calculates the inverse square root of the value in r_input and stores it in r_output
    # Uses the Newton-Raphson method for inverse square root
    magic_num_ff = FakeFloat(signed_mantissa_bits=INV_SQRT_MAGIC_NUM & 0xFFFFFF, exponent=(INV_SQRT_MAGIC_NUM >> 24) & 0xFF)
    r_magic = slice.reserve_register(initial_value=magic_num_ff, name='magic_num', lazy=False)

    # Initial guess for the inverse square root
    e = np.int32(r_input.value.exponent)
    m = r_input.value.signed_mantissa_bits

    sub_term = ((e << 21) | ((m >> 1) & 0x1FFFFF))

    sub_term_ff = FakeFloat(signed_mantissa_bits=sub_term & 0xFFFFFF, exponent=(sub_term >> 24) & 0xFF)
    r_output.value = sub_term_ff

    # Subtract sub_term from the magic number
    slice.raw_sub(reg1=r_magic, reg2=r_output, dest=r_output)

    k = r_output.value.raw_bits
    extend = 0xC0000000 if (k & 0x80000000) else 0x0
    raw_guess = extend | ((k >> 22) << 24) | 0x400000 | (k & 0x3FFFFF)
    guess_ff = FakeFloat(signed_mantissa_bits=raw_guess & 0xFFFFFF, exponent=(raw_guess >> 24) & 0xFF)
    r_output.value = guess_ff

    r_work = r_magic # Reuse the magic number register as a work register for calculations

    # Apply the approximation formula y = y * (1.5 - 0.5 * x * y * y) for 4 iterations
    for _ in range(3):
        slice.operate(a=r_input, b=FF_HALF, dest=r_work, negate_product=True) # -0.5 * x
        slice.operate(a=r_work, b=r_output, dest=r_work) # -0.5 * x * y
        slice.operate(a=r_work, b=r_output, c=FF_THREE_HALVES, dest=r_work) # 1.5 - 0.5 * x * y * y
        slice.operate(a=r_work, b=r_output, dest=r_output) # y * (1.5 - 0.5 * x * y * y)

    slice.release_register(r_work)

# ~12 cycles?
def inv(slice: Slice, r_source: Register, r_output: Register):
    # TODO: check to see if the input source needs to be normalized before calculating the inverse
    mantissa = FakeFloat(signed_mantissa_bits=r_source.value.signed_mantissa_bits, exponent=0)
    new_exponent = FakeFloat(signed_mantissa_bits=FakeFloat(value=1).signed_mantissa_bits, exponent=-r_source.value.exponent)

    slice.set_negative_flag(r_source)

    r_output.value = mantissa
    slice.operate(a=r_output, b=FF_32_17THS, c=FF_46_17THS, dest=r_output, negate_product=True, include_negative_flag_in_product=True) # x0 = -32/17 * mantissa + 48/17
    slice.operate(a=r_output, b=new_exponent, dest=r_output) # x0 * 2^-exponent

    r_work = slice.reserve_register(name='scratch work') # Work register for calculations

    slice.operate(a=r_source, b=FF_ONE, dest=r_source, include_negative_flag_in_product=True)

    for _ in range(6):
        slice.operate(a=r_source, b=r_output, c=FF_TWO, dest=r_work, negate_product=True) # x * x0
        slice.operate(a=r_output, b=r_work, dest=r_output) # x0 * (2 - x * x0)

    slice.operate(a=r_output, b=FF_ONE, dest=r_output, include_negative_flag_in_product=True)

    slice.release_register(r_work)


# ???? cycles
def atan2(slice: Slice, r_y: Register, r_x: Register, r_output: Register):
    # # print(f'Entered atan2 with {slice.free_registers} register{'s' if slice.free_registers != 1 else ''} free')
    # # TODO: implement this correctly in hardware
    # # Calculates the arctangent of y/x and stores it in r_output
    # y_val = float(r_y.value)
    # x_val = float(r_x.value)
    # angle = float(np.arctan2(y_val, x_val))
    # angle_ff = FakeFloat(value=angle)
    # r_output.value = angle_ff

    r_numerator = slice.reserve_register(name='atan2 numerator')
    r_denominator = slice.reserve_register(name='atan2 denominator')

    slice.swap_octant(r_y, r_x, r_numerator, r_denominator)

    r_denominator_inv = slice.reserve_register(name='atan2 1/denominator')
    inv(slice, r_denominator, r_denominator_inv)
    slice.release_register(r_denominator)

    r_z = slice.reserve_register(name='atan2 fraction')
    r_s = slice.reserve_register(name='atan2 fraction**2')

    slice.operate(a=r_numerator, b=r_denominator_inv, dest=r_z)
    slice.release_register(r_numerator)
    slice.release_register(r_denominator_inv)
    slice.operate(a=r_z, b=r_z, dest=r_s)

    slice.operate(a=r_s, b=ATAN2_C9, c=ATAN2_C7, dest=r_output)
    slice.operate(a=r_output, b=r_s, c=ATAN2_C5, dest=r_output)
    slice.operate(a=r_output, b=r_s, c=ATAN2_C3, dest=r_output)
    slice.operate(a=r_output, b=r_s, c=ATAN2_C1, dest=r_output)
    slice.operate(a=r_output, b=r_z, dest=r_output)

    slice.adjust_octant(r_output, r_output)

    slice.release_register(r_s)
    slice.release_register(r_z)


def sin_polynomial(slice: Slice, r_a: Register, r_sin: Register):
    # Calculate the sine polynomial a + a^3 (C1 + a^2 (C2 + a^2 (C3 + a^2 C4)))
    r_a_squared = slice.reserve_register(name='a^2')
    slice.operate(a=r_a, b=r_a, dest=r_a_squared)
    slice.operate(a=r_a_squared, b=SIN_C4, c=SIN_C3, dest=r_sin)
    slice.operate(a=r_sin, b=r_a_squared, c=SIN_C2, dest=r_sin)
    slice.operate(a=r_sin, b=r_a_squared, c=SIN_C1, dest=r_sin)
    slice.operate(a=r_sin, b=r_a_squared, dest=r_sin)
    slice.operate(a=r_sin, b=r_a, c=r_a, dest=r_sin)
    slice.release_register(r_a_squared)


def sin(slice: Slice, r_theta: Register, r_sin: Register):
    r_fold_adjustement = slice.reserve_register(name='Offset for folding theta')
    r_a = slice.reserve_register(name='a')

    # Fold the angle into the range [-pi, pi]
    slice.set_range_flags(r_theta, FF_NEG_PI, FF_PI)
    r_pi = slice.reserve_register(name='pi')
    slice.move(FF_PI, r_pi)

    slice.operate(a=r_pi, b=FF_ONE, c=r_pi, dest=r_fold_adjustement,
        negate_product=True, include_negative_flag_in_product=True, negative_flag_source=Slice.NegativeFlagOpts.SRC_B,
        subtract_c_based_on_flag=True, subtract_flag_source=Slice.NegativeFlagOpts.SRC_A)
    slice.release_register(r_pi)

    slice.operate(a=r_theta, b=FF_ONE, c=r_fold_adjustement, dest=r_a)

    # Fold the angle again into the range [-pi/2, pi/2]
    slice.set_range_flags(r_a, FF_NEG_HALF_PI, FF_HALF_PI)
    r_half_pi = slice.reserve_register(name='pi/2')
    slice.move(FF_HALF_PI, r_half_pi)

    slice.operate(a=r_half_pi, b=FF_ONE, c=r_half_pi, dest=r_fold_adjustement,
        negate_product=True, include_negative_flag_in_product=True, negative_flag_source=Slice.NegativeFlagOpts.SRC_B,
        subtract_c_based_on_flag=True, subtract_flag_source=Slice.NegativeFlagOpts.SRC_A)
    slice.release_register(r_half_pi)

    slice.operate(a=r_a, b=FF_ONE, dest=r_a, include_negative_flag_in_product=True, negative_flag_source=Slice.NegativeFlagOpts.SRC_A)
    slice.operate(a=r_a, b=FF_ONE, dest=r_a, include_negative_flag_in_product=True, negative_flag_source=Slice.NegativeFlagOpts.SRC_B)
    slice.operate(a=r_a, b=FF_ONE, c=r_fold_adjustement, dest=r_a, subtract_c=True)
    slice.release_register(r_fold_adjustement)

    sin_polynomial(slice, r_a, r_sin)
    slice.release_register(r_a)


# Cosine is just straight up cheaper it'd seem
def cos(slice: Slice, r_theta: Register, r_cos: Register):
    r_fold_adjustement = slice.reserve_register(name='Offset for folding theta')
    r_a = slice.reserve_register(name='a')

    # Fold the angle into the range [-pi, pi]
    slice.set_range_flags(r_theta, FF_NEG_PI, FF_PI)
    r_pi = slice.reserve_register(name='pi')
    slice.move(FF_PI, r_pi)

    slice.operate(a=r_pi, b=FF_ONE, c=r_pi, dest=r_fold_adjustement,
        negate_product=True, include_negative_flag_in_product=True, negative_flag_source=Slice.NegativeFlagOpts.SRC_B,
        subtract_c_based_on_flag=True, subtract_flag_source=Slice.NegativeFlagOpts.SRC_A)
    slice.release_register(r_pi)

    slice.operate(a=r_theta, b=FF_ONE, c=r_fold_adjustement, dest=r_a)
    slice.release_register(r_fold_adjustement)

    slice.set_negative_flag(r_a)
    slice.operate(a=r_a, b=FF_ONE, dest=r_a, include_negative_flag_in_product=True)
    slice.operate(a=r_a, b=FF_ONE, c=FF_HALF_PI, dest=r_a, negate_product=True)

    sin_polynomial(slice, r_a, r_cos)
    slice.release_register(r_a)


# Finds the error between the nondimensional time of flight at a point x and the desired nondimensional time of flight
def f_x(slice: Slice, r_x: Register, r_lambda: Register, r_lambda_squared: Register, r_t: Register, r_dest: Register):
    # Calculates the value of the optimization function at x and stores it in r_dest. Requires lambda and lambda squared to be pre-calculated
    # TODO: we might need to be a bit more strategic about the allocation/release of registers here to avoid running out of registers
    r_zeta = slice.reserve_register(name='zeta')
    r_zeta_inv_sqrt = slice.reserve_register(name='1/sqrt(zeta)')
    slice.operate(a=r_x, b=r_x, c=FF_ONE, dest=r_zeta, negate_product=True) # zeta = 1 - x^2
    inv_sqrt(slice, r_zeta, r_zeta_inv_sqrt) # zeta_inv_sqrt = 1/sqrt(zeta)
    r_y_squared = slice.reserve_register(name='y^2')
    slice.operate(a=r_lambda_squared, b=r_zeta, c=FF_ONE, dest=r_y_squared, negate_product=True)
    r_y_inv = slice.reserve_register(name='1/y')
    inv_sqrt(slice, r_y_squared, r_y_inv) # y_inv = 1/sqrt(y_squared)
    r_y = slice.reserve_register(name='y')
    slice.operate(a=r_y_squared, b=r_y_inv, dest=r_y) # y = y/sqrt(y_squared)
    # print(f'Value calculated for y: {float(r_y.value)}')
    slice.release_register(r_y_inv)
    slice.release_register(r_y_squared)
    r_psi_tan2y = slice.reserve_register(name='psi_tan2.y')
    slice.operate(a=r_x, b=r_lambda, c=r_y, dest=r_psi_tan2y, negate_product=True) # y - lambda * x
    slice.operate(a=r_psi_tan2y, b=r_zeta, dest=r_psi_tan2y) # (y - lambda * x) * zeta
    slice.operate(a=r_psi_tan2y, b=r_zeta_inv_sqrt, dest=r_psi_tan2y) # (y - lambda * x) * sqrt(zeta)
    # print(f'Calculated value for sin(phi): {float(r_psi_tan2y.value)}')
    r_psi_tan2x = slice.reserve_register(name='psi_tan2.x')
    slice.operate(a=r_x, b=r_y, dest=r_psi_tan2x) # x * y
    slice.operate(a=r_zeta, b=r_lambda, c=r_psi_tan2x, dest=r_psi_tan2x) # lambda * zeta + x * y
    slice.release_register(r_zeta)
    # print(f'Calculated value for cos(psi): {float(r_psi_tan2x.value)}')
    r_psi = slice.reserve_register(name='psi')
    atan2(slice, r_y=r_psi_tan2y, r_x=r_psi_tan2x, r_output=r_psi)
    # print(f'Calculated value for psi: {float(r_psi.value)}')
    slice.release_register(r_psi_tan2y)
    slice.release_register(r_psi_tan2x)
    slice.operate(a=r_y, b=r_lambda, c=r_x, dest=r_dest, subtract_c=True) # lambda * y - x
    slice.release_register(r_y)
    slice.operate(a=r_zeta_inv_sqrt, b=r_psi, c=r_dest, dest=r_dest) # psi / sqrt(zeta) + lambda * y - x
    slice.operate(a=r_dest, b=r_zeta_inv_sqrt, dest=r_dest) # (psi / sqrt(zeta) + lambda * y - x) / sqrt(zeta)
    slice.operate(a=r_dest, b=r_zeta_inv_sqrt, c=r_t, dest=r_dest, subtract_c=True) # (psi / sqrt(zeta) + lambda * y - x) / zeta - T
    slice.release_register(r_zeta_inv_sqrt)
    slice.release_register(r_psi)


def determine_orbit(slice: Slice, r_p0x: Register, r_p0y: Register, r_p0z: Register,
                        r_p1x:Register, r_p1y:Register, r_p1z:Register,
                        r_t_initial: Register, r_t_final: Register,
                        r_a: Register, r_e: Register, r_i: Register,
                        r_lan: Register, r_augp: Register,
                        r_nu_0: Register, r_nu_1: Register):

    # Calculate the square of the p0 magnitude
    r_p0_squared = slice.reserve_register(name='||p0||^2')
    slice.operate(a=r_p0x, b=r_p0x, dest=r_p0_squared)  # p0x^2
    slice.operate(a=r_p0y, b=r_p0y, c=r_p0_squared, dest=r_p0_squared)  # p0x^2 + p0y^2
    slice.operate(a=r_p0z, b=r_p0z, c=r_p0_squared, dest=r_p0_squared)  # p0x^2 + p0y^2 + p0z^2
    p0x = float(r_p0x.value)
    p0y = float(r_p0y.value)
    p0z = float(r_p0z.value)
    p1x = float(r_p1x.value)
    p1y = float(r_p1y.value)
    p1z = float(r_p1z.value)
    check_value(slice, p0x**2 + p0y**2 + p0z**2, r_p0_squared, 'p0 squared')

    # Get the inverse of p0 magnitude using the square root of the p0 squared value
    r_inv_p0_magnitude = slice.reserve_register(name='1/||p0||')
    inv_sqrt(slice, r_p0_squared, r_inv_p0_magnitude)
    check_value(slice, 1 / (p0x**2 + p0y**2 + p0z**2)**0.5, r_inv_p0_magnitude, 'inv p0 magnitude')

    # Calculate the p0 magnitude
    r_p0_mag = slice.reserve_register(name='||p0||')
    slice.operate(a=r_inv_p0_magnitude, b=r_p0_squared, dest=r_p0_mag)
    slice.release_register(r_p0_squared)
    check_value(slice, (p0x**2 + p0y**2 + p0z**2)**0.5, r_p0_mag, 'p0 magnitude')
    p0_mag = float(r_p0_mag.value)

    # Calculate the p0_hat vector (unit vector in the direction of p0)
    r_p0_hat_x = slice.reserve_register(name='p0_hat.x')
    r_p0_hat_y = slice.reserve_register(name='p0_hat.y')
    r_p0_hat_z = slice.reserve_register(name='p0_hat.z')
    slice.operate(a=r_inv_p0_magnitude, b=r_p0x, dest=r_p0_hat_x)  # p0x * inv_p0_mag
    slice.operate(a=r_inv_p0_magnitude, b=r_p0y, dest=r_p0_hat_y)  # p0y * inv_p0_mag
    slice.operate(a=r_inv_p0_magnitude, b=r_p0z, dest=r_p0_hat_z)  # p0z * inv_p0_mag
    check_value(slice, p0x / (p0x**2 + p0y**2 + p0z**2)**0.5, r_p0_hat_x, 'p0_hat x')
    check_value(slice, p0y / (p0x**2 + p0y**2 + p0z**2)**0.5, r_p0_hat_y, 'p0_hat y')
    check_value(slice, p0z / (p0x**2 + p0y**2 + p0z**2)**0.5, r_p0_hat_z, 'p0_hat z')
    p0x_hat = float(r_p0_hat_x.value)
    p0y_hat = float(r_p0_hat_y.value)
    p0z_hat = float(r_p0_hat_z.value)

    # Calculate the square of the p1 magnitude
    r_p1_squared = slice.reserve_register(name='||p1||^2')
    slice.operate(a=r_p1x, b=r_p1x, dest=r_p1_squared)  # p1x^2
    slice.operate(a=r_p1y, b=r_p1y, c=r_p1_squared, dest=r_p1_squared)  # p1x^2 + p1y^2
    slice.operate(a=r_p1z, b=r_p1z, c=r_p1_squared, dest=r_p1_squared)  # p1x^2 + p1y^2 + p1z^2
    check_value(slice, p1x**2 + p1y**2 + p1z**2, r_p1_squared, 'p1 squared')

    # Get the inverse of p1 magnitude using the square root of the p1 squared value
    r_inv_p1_magnitude = slice.reserve_register(name='1/||p1||')
    inv_sqrt(slice, r_p1_squared, r_inv_p1_magnitude)
    check_value(slice, 1 / (p1x**2 + p1y**2 + p1z**2)**0.5, r_inv_p1_magnitude, 'inv p1 magnitude')

    # Calculate the p1 magnitude
    r_p1_mag = slice.reserve_register(name='||p1||')
    slice.operate(a=r_inv_p1_magnitude, b=r_p1_squared, dest=r_p1_mag)
    slice.release_register(r_p1_squared)
    check_value(slice, (p1x**2 + p1y**2 + p1z**2)**0.5, r_p1_mag, 'p1 magnitude')
    p1_mag = float(r_p1_mag.value)

    # Calculate the p1_hat vector (unit vector in the direction of p1)
    r_p1_hat_x = slice.reserve_register(name='p1_hat.x')
    r_p1_hat_y = slice.reserve_register(name='p1_hat.y')
    r_p1_hat_z = slice.reserve_register(name='p1_hat.z')
    slice.operate(a=r_inv_p1_magnitude, b=r_p1x, dest=r_p1_hat_x)  # p1x * inv_p1_mag
    slice.operate(a=r_inv_p1_magnitude, b=r_p1y, dest=r_p1_hat_y)  # p1y * inv_p1_mag
    slice.operate(a=r_inv_p1_magnitude, b=r_p1z, dest=r_p1_hat_z)  # p1z * inv_p1_mag
    check_value(slice, p1x / (p1x**2 + p1y**2 + p1z**2)**0.5, r_p1_hat_x, 'p1_hat x')
    check_value(slice, p1y / (p1x**2 + p1y**2 + p1z**2)**0.5, r_p1_hat_y, 'p1_hat y')
    check_value(slice, p1z / (p1x**2 + p1y**2 + p1z**2)**0.5, r_p1_hat_z, 'p1_hat z')
    p1x_hat = float(r_p1_hat_x.value)
    p1y_hat = float(r_p1_hat_y.value)
    p1z_hat = float(r_p1_hat_z.value)

    # "Pack" the p0 inverse magnitude and the p1 inverse magnitude together so that we can recover them later without dividing
    r_packed_p0_p1_inv = slice.reserve_register(name='1/(||p1|| * ||p2||)')
    slice.operate(a=r_inv_p0_magnitude, b=r_inv_p1_magnitude, dest=r_packed_p0_p1_inv)
    slice.operate(a=r_inv_p1_magnitude, b=r_inv_p0_magnitude, c=r_packed_p0_p1_inv, dest=r_packed_p0_p1_inv)
    slice.operate(a=r_packed_p0_p1_inv, b=FF_HALF, dest=r_packed_p0_p1_inv)
    slice.release_register(r_inv_p0_magnitude)
    slice.release_register(r_inv_p1_magnitude)

    # Calculate the cross product of p0_hat and p1_hat to get the normal vector
    r_hx = slice.reserve_register(name='h.x')
    r_hy = slice.reserve_register(name='h.y')
    r_hz = slice.reserve_register(name='h.z')
    slice.operate(a=r_p0_hat_z, b=r_p1_hat_y, dest=r_hx)  # p0_hat_y * p1_hat_z
    slice.operate(a=r_p0_hat_y, b=r_p1_hat_z, c=r_hx, dest=r_hx, subtract_c=True)  # p0_hat_y * p1_hat_z - p0_hat_z * p1_hat_y
    slice.operate(a=r_p0_hat_x, b=r_p1_hat_z, dest=r_hy)  # p0_hat_z * p1_hat_x
    slice.operate(a=r_p0_hat_z, b=r_p1_hat_x, c=r_hy, dest=r_hy, subtract_c=True)  # p0_hat_z * p1_hat_x - p0_hat_x * p1_hat_z
    slice.operate(a=r_p0_hat_y, b=r_p1_hat_x, dest=r_hz)  # p0_hat_x * p1_hat_y
    slice.operate(a=r_p0_hat_x, b=r_p1_hat_y, c=r_hz, dest=r_hz, subtract_c=True)  # p0_hat_x * p1_hat_y - p0_hat_y * p1_hat_x
    check_value(slice, p0y_hat * p1z_hat - p0z_hat * p1y_hat, r_hx, 'h x')
    check_value(slice, p0z_hat * p1x_hat - p0x_hat * p1z_hat, r_hy, 'h y')
    check_value(slice, p0x_hat * p1y_hat - p0y_hat * p1x_hat, r_hz, 'h z')
    h_x = float(r_hx.value)
    h_y = float(r_hy.value)
    h_z = float(r_hz.value)

    # Calculate the inverse magnitude of the normal vector
    r_h_squared = slice.reserve_register(name='||h||^2')
    r_inv_h_magnitude = slice.reserve_register(name='1/||h||')
    slice.operate(a=r_hx, b=r_hx, dest=r_h_squared)  # h_x^2
    slice.operate(a=r_hy, b=r_hy, c=r_h_squared, dest=r_h_squared)  # h_x^2 + h_y^2
    slice.operate(a=r_hz, b=r_hz, c=r_h_squared, dest=r_h_squared)  # h_x^2 + h_y^2 + h_z^2
    inv_sqrt(slice, r_h_squared, r_inv_h_magnitude)
    check_value(slice, h_x**2 + h_y**2 + h_z**2, r_h_squared, 'h squared')
    check_value(slice, 1 / (h_x**2 + h_y**2 + h_z**2)**0.5, r_inv_h_magnitude, 'inv h magnitude')
    slice.release_register(r_h_squared)


    # TODO: add a check to make sure that the magnitude is large enough to have a well-defined normal

    # Calculate the normalzed normal vector
    # ($\hat{h} = \vec{h} \frac{1}{|\vec{h}|}$)
    r_h_hat_x = slice.reserve_register(name='h_hat.x')
    r_h_hat_y = slice.reserve_register(name='h_hat.y')
    r_h_hat_z = slice.reserve_register(name='h_hat.z')
    slice.operate(a=r_inv_h_magnitude, b=r_hx, dest=r_h_hat_x)  # h_x * inv_h_mag
    slice.operate(a=r_inv_h_magnitude, b=r_hy, dest=r_h_hat_y)  # h_y * inv_h_mag
    slice.operate(a=r_inv_h_magnitude, b=r_hz, dest=r_h_hat_z)  # h_z * inv_h_mag
    slice.release_register(r_inv_h_magnitude)
    check_value(slice, h_x / (h_x**2 + h_y**2 + h_z**2)**0.5, r_h_hat_x, 'h_hat x')
    check_value(slice, h_y / (h_x**2 + h_y**2 + h_z**2)**0.5, r_h_hat_y, 'h_hat y')
    check_value(slice, h_z / (h_x**2 + h_y**2 + h_z**2)**0.5, r_h_hat_z, 'h_hat z')
    h_hat_x = float(r_h_hat_x.value)
    h_hat_y = float(r_h_hat_y.value)
    h_hat_z = float(r_h_hat_z.value)
    slice.release_register(r_hx)
    slice.release_register(r_hy)
    slice.release_register(r_hz)

    # Find the axis to rotate around to bring the perifocal plane to the xy plane
    r_rx = slice.reserve_register(name='r.x')
    r_ry = slice.reserve_register(name='r.y')
    slice.operate(a=r_h_hat_y, b=FF_ONE, dest=r_rx, negate_product=True)  # -h_hat_y
    slice.move(a=r_h_hat_x, dest=r_ry)  # h_hat_x
    slice.release_register(r_h_hat_x)
    slice.release_register(r_h_hat_y)

    # Calculate the square of the r magnitude
    r_r_squared = slice.reserve_register(name='||r||^2')
    slice.operate(a=r_rx, b=r_rx, dest=r_r_squared)  # r_x^2
    slice.operate(a=r_ry, b=r_ry, c=r_r_squared, dest=r_r_squared)  # r_x^2 + r_y^2
    check_value(slice, (-h_hat_y)**2 + (h_hat_x)**2, r_r_squared, 'r squared')

    # Calculate the inverse magnitude of the rotation vector
    r_inv_r_magnitude = slice.reserve_register(name='1/||r||')
    inv_sqrt(slice, r_r_squared, r_inv_r_magnitude)
    slice.release_register(r_r_squared)
    check_value(slice, 1 / ((-h_hat_y)**2 + (h_hat_x)**2)**0.5, r_inv_r_magnitude, 'inv r magnitude')

    # Use the inverse magnitude of the rotaion vector to caclulate the normalized rotation vector
    # ($\hat{r} = \vec{r} \frac{1}{|\vec{r}|}$)
    r_r_hat_x = slice.reserve_register(name='r_hat.x')
    r_r_hat_y = slice.reserve_register(name='r_hat.y')
    slice.operate(a=r_inv_r_magnitude, b=r_rx, dest=r_r_hat_x)  # r_x * inv_r_mag
    slice.operate(a=r_inv_r_magnitude, b=r_ry, dest=r_r_hat_y)  # r_y * inv_r_mag
    slice.release_register(r_inv_r_magnitude)
    check_value(slice, (-h_hat_y) / ((-h_hat_y)**2 + (h_hat_x)**2)**0.5, r_r_hat_x, 'r_hat x')
    check_value(slice, (h_hat_x) / ((-h_hat_y)**2 + (h_hat_x)**2)**0.5, r_r_hat_y, 'r_hat y')
    r_hat_x = float(r_r_hat_x.value)
    r_hat_y = float(r_r_hat_y.value)

    # Calculate the longitude of the ascending node (LAN)
    # ($\Omega = \atan{\frac{r_hat_y}{r_hat_x}}$)
    atan2(slice, r_r_hat_y, r_r_hat_x, r_lan)
    check_value(slice, np.arctan2(r_hat_y, r_hat_x), r_lan, 'LAN')

    # Calculate the sine of the inclination angle
    # ($\sin(i) = \vec{r} \cdot \hat{r}$)
    r_inc_sin = slice.reserve_register(name='sin(i)')
    slice.operate(a=r_rx, b=r_r_hat_x, dest=r_inc_sin)  # rx * r_hatx
    slice.operate(a=r_ry, b=r_r_hat_y, c=r_inc_sin, dest=r_inc_sin)  # rx * r_hatx + ry * r_haty
    check_value(slice, r_hat_x * (-h_hat_y) + r_hat_y * (h_hat_x), r_inc_sin, 'sin(i)')
    slice.release_register(r_rx)
    slice.release_register(r_ry)

    # Calculate the cosine of the inclination angle
    # ($\cos(i) = \hat{h}_z$) yup that's it. Two dimensions are nice
    r_inc_cos = slice.reserve_register(name='cos(i)')
    slice.operate(a=r_h_hat_z, b=FF_ONE, dest=r_inc_cos)  # h_hatz
    check_value(slice, h_hat_z, r_inc_cos, 'cos(i)')
    slice.release_register(r_h_hat_z)

    # We also use 1 - cos(i) a lot, so assign it to a value v
    r_inc_v = slice.reserve_register(name='1 - cos(i)') # v is 1 - cos(i)
    slice.operate(a=r_inc_cos, b=FF_ONE, c=FF_ONE, dest=r_inc_v, negate_product=True)  # 1 - cos_i
    check_value(slice, 1 - h_hat_z, r_inc_v, '1 - cos(i)')


    # Flip the sign of the inclination if the sign of sin is negative
    slice.set_negative_flag(r_inc_sin)
    slice.operate(a=r_r_hat_x, b=FF_ONE, dest=r_r_hat_x, include_negative_flag_in_product=True)
    slice.operate(a=r_r_hat_y, b=FF_ONE, dest=r_r_hat_y, include_negative_flag_in_product=True)
    slice.operate(a=r_inc_sin, b=FF_ONE, dest=r_inc_sin, include_negative_flag_in_product=True)
    inc_v = float(r_inc_v.value)
    r_hat_x = float(r_r_hat_x.value)
    r_hat_y = float(r_r_hat_y.value)

    # Find the inclination using ($i = \atan{\frac{\sin(i)}{\cos(i)}}$)
    atan2(slice, r_inc_sin, r_inc_cos, r_i)
    check_value(slice, np.atan2(float(r_inc_sin.value), float(r_inc_cos.value)), r_i, 'inclination')
    inclination = float(r_i.value)

    # We want to rotate to undo the inclination, so flip the sign of sin(i) again
    slice.operate(a=r_inc_sin, b=FF_ONE, dest=r_inc_sin, negate_product=True)
    check_value(slice, np.sin(-inclination), r_inc_sin, 'sin(-i)')
    check_value(slice, np.cos(-inclination), r_inc_cos, 'cos(-i)')
    inc_sin = float(r_inc_sin.value)
    inc_cos = float(r_inc_cos.value)

    # Find the R_{1,3} term of the rotation matrix
    # ($R_{1,3} = \hat{r}_x * sin(i)$)
    r_x_sin = slice.reserve_register(name='r_hat.x * sin(i)')
    slice.operate(a=r_r_hat_x, b=r_inc_sin, dest=r_x_sin)  # r_hatx * sin(i)

    # Find the R_{2,3} term of the rotation matrix
    # ($R_{2,3} = \hat{r}_y * sin(i
    r_y_sin = slice.reserve_register(name='r_hat.y * sin(i)')
    slice.operate(a=r_r_hat_y, b=r_inc_sin, dest=r_y_sin)  # r_haty * sin(i)

    # Find the R_{1,2} and R_{2,1} terms of the rotation matrix
    # ($R_{1,2} = R_{2,1} = \hat{r}_x \hat{r}_y (1 - \cos(i)$)
    r_x_y_v = slice.reserve_register(name='r_hat.x * r_hat.y * (1 - cos(i))')
    slice.operate(a=r_r_hat_y, b=r_inc_v, dest=r_x_y_v)  # r_hatx * r_haty
    slice.operate(a=r_x_y_v, b=r_r_hat_x, dest=r_x_y_v)  # r_hatx * r_haty * (1 - cos(i))

    # Find the term R_{1,1} of the rotation matrix
    # ($R_{1,1} = \hat{r}_x^2 (1 -\cos(i)) + \cos(i)$)
    r_x_squared = slice.reserve_register(name='r_hat.x^2')
    r_x_squared_v = slice.reserve_register(name='r_hat.x^2 * (1 - cos(i))', lazy=False)
    r_diag_x = slice.reuse_register(r_x_squared_v, name='r_hat.x^2 * (1 - cos(i)) + cos(i)')
    slice.operate(a=r_r_hat_x, b=r_r_hat_x, dest=r_x_squared)  # r_hatx^2
    slice.operate(a=r_x_squared, b=r_inc_v, dest=r_x_squared_v)  # r_hatx^2 * cos(i)
    slice.operate(a=r_x_squared_v, b=FF_ONE, c=r_inc_cos, dest=r_diag_x)  # r_hatx^2 + r_haty^2 * cos(i)
    slice.release_register(r_r_hat_x)
    slice.release_register(r_x_squared)
    slice.release_register(r_x_squared_v)
    check_value(slice, r_hat_x**2 * inc_v + inc_cos, r_diag_x, 'r_hat_x**2 * (1 - cos(i)) + cos(i)')

    # Find the term R_{2,2} of the rotation matrix
    # ($R_{2,2} = \hat{r}_y^2 (1 -\cos(i)) + \cos(i)$)
    r_y_squared = slice.reserve_register(name='r_hat.y^2')
    r_y_squared_v = slice.reserve_register(name='r_hat.y^2 * (1 - cos(i))', lazy=False)
    r_diag_y = slice.reuse_register(r_y_squared_v, name='r_hat.y^2 * (1 - cos(i)) + cos(i)')
    slice.operate(a=r_r_hat_y, b=r_r_hat_y, dest=r_y_squared)  # r_haty^2
    slice.operate(a=r_y_squared, b=r_inc_v, dest=r_y_squared_v)  # r_haty^2 * cos(i)
    slice.operate(a=r_y_squared_v, b=FF_ONE, c=r_inc_cos, dest=r_diag_y)  # r_haty^2 + r_hatx^2 * cos(i)
    slice.release_register(r_r_hat_y)
    slice.release_register(r_y_squared)
    slice.release_register(r_y_squared_v)
    check_value(slice, r_hat_y**2 * inc_v + inc_cos, r_diag_y, 'r_hat_y^2 + r_hat_x^2 * cos(i)')

    # Clean up the the trig functions used to generate the rotation matrix
    slice.release_register(r_inc_sin)
    slice.release_register(r_inc_cos)
    slice.release_register(r_inc_v)

    # Calculate the expected values for the rotated vectors
    rotation_quat = quaternion.from_rotation_vector(np.array((r_hat_x, r_hat_y, 0)) * -inclination)
    p0_hat_rot, p1_hat_rot = quaternion.rotate_vectors(rotation_quat, (np.array((p0x_hat, p0y_hat, p0z_hat)), np.array((p1x_hat, p1y_hat, p1z_hat))))
    p0_rot, p1_rot = quaternion.rotate_vectors(rotation_quat, (np.array((p0x, p0y, p0z)), np.array((p1x, p1y, p1z))))

    # Rotate p0_hat to the xy plane using the rotation matrix
    r_p0xy_hat_x = slice.reserve_register(name='p0xy_hat.x')
    r_p0xy_hat_y = slice.reserve_register(name='p0xy_hat.y')
    slice.operate(a=r_p0_hat_x, b=r_diag_x, dest=r_p0xy_hat_x)  # diag_x * p0_hat_x
    slice.operate(a=r_p0_hat_y, b=r_x_y_v, c=r_p0xy_hat_x, dest=r_p0xy_hat_x)  # diag_x * p0_hat_x + xyv * p0_hat_y
    slice.operate(a=r_p0_hat_z, b=r_y_sin, c=r_p0xy_hat_x, dest=r_p0xy_hat_x)  # diag_x * p0_hat_x + xyv * p0_hat_y + ys * p0_hat_z
    slice.operate(a=r_p0_hat_x, b=r_x_y_v, dest=r_p0xy_hat_y)
    slice.operate(a=r_p0_hat_y, b=r_diag_y, c=r_p0xy_hat_y, dest=r_p0xy_hat_y)
    slice.operate(a=r_p0_hat_z, b=r_x_sin, c=r_p0xy_hat_y, dest=r_p0xy_hat_y, negate_product=True)
    slice.release_register(r_p0_hat_x)
    slice.release_register(r_p0_hat_y)
    slice.release_register(r_p0_hat_z)
    check_value(slice, float(p0_hat_rot[0]), r_p0xy_hat_x, 'p0xy_hat x')
    check_value(slice, float(p0_hat_rot[1]), r_p0xy_hat_y, 'p0xy_hat y')
    p0xy_hat_x = float(r_p0xy_hat_x.value)
    p0xy_hat_y = float(r_p0xy_hat_y.value)

    # Rotate p1_hat to the xy plane using the rotation matrix
    r_p1xy_hat_x = slice.reserve_register(name='p1xy_hat.x')
    r_p1xy_hat_y = slice.reserve_register(name='p1xy_hat.y')
    slice.operate(a=r_diag_x, b=r_p1_hat_x, dest=r_p1xy_hat_x)  # diag_x * p1_hat_x
    slice.operate(a=r_x_y_v, b=r_p1_hat_y, c=r_p1xy_hat_x, dest=r_p1xy_hat_x)  # diag_x * p1_hat + r_hat_x * xyv
    slice.operate(a=r_y_sin, b=r_p1_hat_z, c=r_p1xy_hat_x, dest=r_p1xy_hat_x)  # diag_x * p1_hat + r_hat_x * xyv + ys * p1_hat_z
    slice.operate(a=r_x_sin, b=r_p1_hat_z, dest=r_p1xy_hat_y) # xs * p1_hat_z
    slice.operate(a=r_diag_y, b=r_p1_hat_y, c=r_p1xy_hat_y, dest=r_p1xy_hat_y, subtract_c=True) # diag_y * p1_hat_y - xs * p1_hat_z
    slice.operate(a=r_x_y_v, b=r_p1_hat_x, c=r_p1xy_hat_y, dest=r_p1xy_hat_y) # diag_y * p1_hat_y + xs * p1_hat_z - xyv * p1_hat_x
    slice.release_register(r_p1_hat_x)
    slice.release_register(r_p1_hat_y)
    slice.release_register(r_p1_hat_z)
    check_value(slice, float(p1_hat_rot[0]), r_p1xy_hat_x, 'p1xy_hat x')
    check_value(slice, float(p1_hat_rot[1]), r_p1xy_hat_y, 'p1xy_hat y')
    p1xy_hat_x = float(r_p1xy_hat_x.value)
    p1xy_hat_y = float(r_p1xy_hat_y.value)

    # Rotate the p0 vector to the xy plane using the rotation matrix
    r_p0xy_x = slice.reserve_register(name='p0xy.x')
    r_p0xy_y = slice.reserve_register(name='p0xy.y')
    slice.operate(a=r_diag_x, b=r_p0x, dest=r_p0xy_x)  # diag_x * p0x
    slice.operate(a=r_x_y_v, b=r_p0y, c=r_p0xy_x, dest=r_p0xy_x)  # diag_x * p0x + r_hat_x * xyv
    slice.operate(a=r_y_sin, b=r_p0z, c=r_p0xy_x, dest=r_p0xy_x)  # diag_x * p0x + r_hat_x * xyv + ys * p0z
    slice.operate(a=r_x_sin, b=r_p0z, dest=r_p0xy_y) # xs * p0z
    slice.operate(a=r_diag_y, b=r_p0y, c=r_p0xy_y, dest=r_p0xy_y, subtract_c=True) # diag_y * p0y - xs * p0z
    slice.operate(a=r_x_y_v, b=r_p0x, c=r_p0xy_y, dest=r_p0xy_y) # diag_y * p0y + xs * p0z - xyv * p0x
    check_value(slice, float(p0_rot[0]), r_p0xy_x, 'p0xy x')
    check_value(slice, float(p0_rot[1]), r_p0xy_y, 'p0xy y')
    slice.release_register(r_p0x)
    slice.release_register(r_p0y)
    slice.release_register(r_p0z)
    p0xy_x = float(r_p0xy_x.value)
    p0xy_y = float(r_p0xy_y.value)

    # Rotate the p1 vector to the xy plane using the rotation matrix
    r_p1xy_x = slice.reserve_register(name='p1xy.x')
    r_p1xy_y = slice.reserve_register(name='p1xy.y')
    slice.operate(a=r_diag_x, b=r_p1x, dest=r_p1xy_x)  # diag_x * p1x
    slice.operate(a=r_x_y_v, b=r_p1y, c=r_p1xy_x, dest=r_p1xy_x)  # diag_x * p1x + r_hat_x * xyv
    slice.operate(a=r_y_sin, b=r_p1z, c=r_p1xy_x, dest=r_p1xy_x)  # diag_x * p1x + r_hat_x * xyv + ys * p1z
    slice.operate(a=r_x_sin, b=r_p1z, dest=r_p1xy_y) # xs * p1z
    slice.operate(a=r_diag_y, b=r_p1y, c=r_p1xy_y, dest=r_p1xy_y, subtract_c=True) # diag_y * p1y - xs * p1z
    slice.operate(a=r_x_y_v, b=r_p1x, c=r_p1xy_y, dest=r_p1xy_y) # diag_y * p1y + xs * p1z - xyv * p1x
    check_value(slice, float(p1_rot[0]), r_p1xy_x, 'p1xy x')
    check_value(slice, float(p1_rot[1]), r_p1xy_y, 'p1xy y')
    slice.release_register(r_p1x)
    slice.release_register(r_p1y)
    slice.release_register(r_p1z)
    p1xy_x = float(r_p1xy_x.value)
    p1xy_y = float(r_p1xy_y.value)

    # Clean up the rotation matrix
    slice.release_register(r_diag_x)
    slice.release_register(r_diag_y)
    slice.release_register(r_x_sin)
    slice.release_register(r_y_sin)
    slice.release_register(r_x_y_v)


    # Find the chord of the triangle formed by p0xy and p1xy ($c = |\vec{p}_{1,xy} - \vec{p}_{0,xy}|$)
    r_dx = slice.reserve_register(name='dx')
    r_dy = slice.reserve_register(name='dy')
    r_chord_squared = slice.reserve_register(name='chord^2')
    slice.operate(a=r_p1xy_x, b=FF_ONE, c=r_p0xy_x, dest=r_dx, negate_product=True)  # p1xy_x - p0xy_x
    slice.operate(a=r_p1xy_y, b=FF_ONE, c=r_p0xy_y, dest=r_dy, negate_product=True)  # p1xy_y - p0xy_y
    slice.operate(a=r_dx, b=r_dx, dest=r_chord_squared)  # dx^2
    slice.operate(a=r_dy, b=r_dy, c=r_chord_squared, dest=r_chord_squared)  # dx^2 + dy^2
    slice.release_register(r_dx)
    slice.release_register(r_dy)
    check_value(slice, (p1xy_x - p0xy_x)**2 + (p1xy_y - p0xy_y)**2, r_chord_squared, 'chord squared')
    r_chord = slice.reserve_register(name='chord')
    r_chord_inv = slice.reserve_register(name='1/chord')
    inv_sqrt(slice, r_chord_squared, r_chord_inv)
    slice.operate(a=r_chord_inv, b=r_chord_squared, dest=r_chord)
    slice.release_register(r_chord_squared)
    slice.release_register(r_p0xy_x)
    slice.release_register(r_p0xy_y)
    slice.release_register(r_p1xy_x)
    slice.release_register(r_p1xy_y)
    check_value(slice, ((p1xy_x - p0xy_x)**2 + (p1xy_y - p0xy_y)**2)**0.5, r_chord, 'chord')
    check_value(slice, 1 / ((p1xy_x - p0xy_x)**2 + (p1xy_y - p0xy_y)**2)**0.5, r_chord_inv, 'inv chord')
    chord = float(r_chord.value)

    # Calculate the semiperimeter of the triangle formed by p0xy and p1xy ($s = \frac{|\vec{p}_{0,xy}| + |\vec{p}_{1,xy}| + c}{2}$)
    r_semiperimeter = slice.reserve_register(name='semiperimeter')
    r_semiperimeter_inv = slice.reserve_register(name='1/semiperimeter')
    slice.operate(a=r_chord, b=FF_ONE, c=r_p0_mag, dest=r_semiperimeter)  # chord + p0_mag
    slice.operate(a=r_semiperimeter, b=FF_ONE, c=r_p1_mag, dest=r_semiperimeter)  # chord + p0_mag + p1_mag
    slice.operate(a=r_semiperimeter, b=FF_HALF, dest=r_semiperimeter)  # (chord + p0_mag + p1_mag) / 2
    inv(slice, r_semiperimeter, r_semiperimeter_inv)
    check_value(slice, (chord + float(r_p0_mag.value) + float(r_p1_mag.value)) / 2, r_semiperimeter, 'semiperimeter')
    check_value(slice, 2 / (chord + float(r_p0_mag.value) + float(r_p1_mag.value)), r_semiperimeter_inv, 'inv semiperimeter')
    semiperimeter = float(r_semiperimeter.value)

    # Calculate the normal vector in the perifocal plane ($\hat{h} = \hat{p}_0 \times \hat{p}_1$)
    # This will be used to see if the transfer angle is greater than 180 degrees, which will require some signs to be flipped
    # We save whether or not this sign should be flipped using the slice's negative flag
    r_hp = slice.reserve_register(name='Normal vector, perifocal')
    slice.operate(a=r_p0xy_hat_x, b=r_p1xy_hat_y, dest=r_hp)
    slice.operate(a=r_p1xy_hat_x, b=r_p0xy_hat_y, c=r_hp, dest=r_hp, negate_product=True)
    check_value(slice, p0xy_hat_x * p1xy_hat_y - p0xy_hat_y * p1xy_hat_x, r_hp, 'Normal vector in the perifocal')
    slice.set_negative_flag(r_hp)
    slice.release_register(r_hp)

    # Calculate lambda ($\lambda = \sqrt{1 - \frac{c}{s}}$)
    r_lambda_squared = slice.reserve_register(name='lambda^2')
    r_lambda_inv = slice.reserve_register(name='1/lambda')
    r_lambda = slice.reserve_register(name='lambda')
    slice.operate(a=r_chord, b=r_semiperimeter_inv, c=FF_ONE, dest=r_lambda_squared, negate_product=True)  # 1 - chord / semiperimeter
    inv_sqrt(slice, r_lambda_squared, r_lambda_inv)
    slice.operate(a=r_lambda_squared, b=r_lambda_inv, dest=r_lambda, include_negative_flag_in_product=True)  # sqrt(1 - chord / semiperimeter)
    slice.release_register(r_lambda_inv)
    slice.release_register(r_chord)
    check_value(slice, (1 - chord / semiperimeter)**0.5 * (-1 if slice.negative_flag else 1), r_lambda, 'lambda')
    check_value(slice, 1 - chord / semiperimeter, r_lambda_squared, 'lambda squared')
    lambda_val = float(r_lambda.value)

    # Find the target non-dimensional time of flight ($T = \sqrt{\frac{2 \mu}{s^3}} (t_f - t_i)$)
    r_t_squared = slice.reserve_register(name='T^2')
    r_t_inv = slice.reserve_register(name='1/T')
    r_t = slice.reserve_register(name='T')
    slice.operate(a=FF_TWO_MU, b=r_semiperimeter_inv, dest=r_t_squared)
    slice.operate(a=r_t_squared, b=r_semiperimeter_inv, dest=r_t_squared)
    slice.operate(a=r_t_squared, b=r_semiperimeter_inv, dest=r_t_squared)
    inv_sqrt(slice, r_t_squared, r_t_inv)
    slice.operate(a=r_t_final, b=FF_ONE, c=r_t_initial, dest=r_t, subtract_c=True)
    slice.operate(a=r_t, b=r_t_inv, dest=r_t)
    slice.operate(a=r_t, b=r_t_squared, dest=r_t)
    inv(slice, r_t, r_t_inv)
    slice.release_register(r_t_squared)
    slice.release_register(r_semiperimeter_inv)
    check_value(slice, (2 * FF_MU.value / semiperimeter**3)**0.5 * (float(r_t_final.value) - float(r_t_initial.value)), r_t, 't')
    t = float(r_t.value)

    # Find the initial guess for the time of flight equation ($T_1 = \frac{2}{3} (1 - \lambda^2)$)
    r_t1 = slice.reserve_register(name='T1')
    slice.operate(a=r_lambda_squared, b=FF_ONE, c=FF_ONE, dest=r_t1, negate_product=True)
    slice.operate(a=r_t1, b=FF_TWO_THIRDS, dest=r_t1)  # 2/3 * (1 - lambda^2)
    check_value(slice, 2/3 * (1 - lambda_val**2), r_t1, 't1')
    t1 = float(r_t1.value)

    # Derive the initial guess for x0 and x1 from the non-dimensional times of flight
    r_x0 = slice.reserve_register(name='x0')
    r_x1 = slice.reserve_register(name='x1')
    slice.operate(a=r_t_inv, b=r_t1, dest=r_x0)  # t1 / t
    slice.operate(a=r_x0, b=FF_TWO, c=FF_ONE, dest=r_x0, subtract_c=True) # 2 * t1 / t - 1
    slice.operate(a=r_x0, b=FF_101_PERCENT, dest=r_x1) # 65/64 * (2 * t1 / t - 1)
    slice.release_register(r_t_inv)
    slice.release_register(r_t1)
    check_value(slice, 2 * t1 / t - 1, r_x0, 'x0')
    check_value(slice, 1.01 * (2 * t1 / t - 1), r_x1, 'x1')
    x0 = float(r_x0.value)
    x1 = float(r_x1.value)

    # Calculate f(x0)
    r_f_x0 = slice.reserve_register(name='f(x0)')
    f_x(slice, r_x=r_x0, r_lambda=r_lambda, r_lambda_squared=r_lambda_squared, r_t=r_t, r_dest=r_f_x0)
    zeta_x0 = (1 - x0**2)
    y_x0 = (1 - lambda_val**2 * zeta_x0)**0.5
    psi_x0_tan2x = x0 * y_x0 + lambda_val * zeta_x0
    psi_x0_tan2y = (y_x0 - lambda_val * x0) * zeta_x0**0.5
    psi_x0 = np.atan2(psi_x0_tan2y, psi_x0_tan2x)
    t_x0 = (psi_x0 / (zeta_x0**0.5) - x0 + lambda_val * y_x0) / zeta_x0
    check_value(slice, t_x0 - t, r_f_x0, 'f(x0)')
    f_x0 = float(r_f_x0.value)

    # Calculate f(x1)
    r_f_x1 = slice.reserve_register(name='f(x1)')
    f_x(slice, r_x=r_x1, r_lambda=r_lambda, r_lambda_squared=r_lambda_squared, r_t=r_t, r_dest=r_f_x1)
    zeta_x1 = (1 - x1**2)
    y_x1 = (1 - lambda_val**2 * zeta_x1)**0.5
    psi_x1_tan2x = x1 * y_x1 + lambda_val * zeta_x1
    psi_x1_tan2y = (y_x1 - lambda_val * x1) * zeta_x1**0.5
    psi_x1 = np.arctan2(psi_x1_tan2y, psi_x1_tan2x)
    t_x1 = (psi_x1 / (zeta_x1**0.5) - x1 + lambda_val * y_x1) / zeta_x1
    check_value(slice, t_x1 - t, r_f_x1, 'f(x1)')
    f_x1 = float(r_f_x1.value)

    # Prepare for a loop
    slice.reset_iterations()

    while not slice.are_iterations_done:
        # Use the secant method to find the next guess for x ($x_{new} = x_1 - f(x_1) \frac{x_1 - x_0}{f(x_1) - f(x_0)}$)
        r_x_new = slice.reserve_register(name='x_new')
        slice.operate(a=r_f_x1, b=FF_ONE, c=r_f_x0, dest=r_x_new, subtract_c=True)
        r_temp = slice.reserve_register(name='temp')
        inv(slice, r_x_new, r_temp)
        slice.operate(a=r_x1, b=FF_ONE, c=r_x0, dest=r_x_new, subtract_c=True)
        slice.operate(a=r_x_new, b=r_temp, dest=r_x_new)
        slice.operate(a=r_x_new, b=r_f_x1, c=r_x1, dest=r_x_new, negate_product=True)
        slice.release_register(r_temp)
        check_value(slice, x1 - f_x1 * (x1 - x0) / (f_x1 - f_x0), r_x_new, 'x_new')

        # Get the f value for the new x
        r_f_x_new = slice.reserve_register(name='f(x_new)')
        f_x(slice, r_x=r_x_new, r_lambda=r_lambda, r_lambda_squared=r_lambda_squared, r_t=r_t, r_dest=r_f_x_new)

        # Copy the new values into the old values for the next iteration
        slice.move(a=r_x1, dest=r_x0)  # x0 = x1
        slice.move(a=r_f_x1, dest=r_f_x0)  # f_x0 = f_x1
        slice.move(a=r_x_new, dest=r_x1)  # x1 = x_new
        slice.move(a=r_f_x_new, dest=r_f_x1)  # f_x1 = f_x_new
        x0, f_x0 = float(r_x0.value), float(r_f_x0.value)
        x1, f_x1 = float(r_x1.value), float(r_f_x1.value)

        # Clean up the registers for the next iteration
        slice.release_register(r_x_new)
        slice.release_register(r_f_x_new)
        slice.update_iterations(r_f_x1, FF_NEG_ITR_TOL, FF_ITR_TOL)

    # Get the final value for x
    r_x_final = slice.reserve_register(name='x_final')
    slice.operate(a=r_x1, b=FF_ONE, dest=r_x_final)  # x_final = x1
    check_value(slice, x1, r_x_final, 'x_final') # Mostly a formality
    slice.release_register(r_x0)
    slice.release_register(r_x1)
    slice.release_register(r_f_x0)
    slice.release_register(r_f_x1)
    slice.release_register(r_t)
    x_final = float(r_x_final.value)

    # Calculate the matching final value for y
    r_y_final = slice.reserve_register(name='y_final')
    r_y_final_squared = slice.reserve_register(name='y_final^2')
    r_y_final_inv = slice.reserve_register(name='1/y_final')
    slice.operate(a=r_x_final, b=r_x_final, c=FF_ONE, dest=r_y_final_squared, negate_product=True)  # 1 - x_final^2
    slice.operate(a=r_y_final_squared, b=r_lambda_squared, c=FF_ONE, dest=r_y_final_squared, negate_product=True)  # 1 - lambda^2 * (1 - x_final^2)
    inv_sqrt(slice, r_y_final_squared, r_y_final_inv)
    slice.operate(a=r_y_final_squared, b=r_y_final_inv, dest=r_y_final)  # sqrt(1 - lambda^2 * (1 - x_final^2))
    check_value(slice, (1 - lambda_val**2 * (1 - x1**2))**0.5, r_y_final, 'y_final')
    slice.release_register(r_y_final_squared)
    slice.release_register(r_y_final_inv)
    slice.release_register(r_lambda_squared)
    y_final = float(r_y_final.value)

    # Calculate gamma ($\sqrt{\frac{\mu * s}{2}}$)
    r_gamma = slice.reserve_register(name='gamma')
    r_gamma_squared = slice.reserve_register(name='gamma^2')
    r_gamma_inv = slice.reserve_register(name='1/gamma')
    slice.operate(a=r_semiperimeter, b=FF_HALF_MU, dest=r_gamma_squared)
    inv_sqrt(slice, r_gamma_squared, r_gamma_inv)
    slice.operate(a=r_gamma_squared, b=r_gamma_inv, dest=r_gamma)
    slice.release_register(r_semiperimeter)
    slice.release_register(r_gamma_squared)
    slice.release_register(r_gamma_inv)
    check_value(slice, (0.5 * MU_KERBIN * semiperimeter)**0.5, r_gamma, 'gamma')
    gamma = float(r_gamma.value)

    # Calculate rho ($\frac{|\vec{p_0}| - |\vec{p_1}|}{c}$)
    r_rho = slice.reserve_register(name='rho')
    slice.operate(a=r_p1_mag, b=FF_ONE, c=r_p0_mag, dest=r_rho, negate_product=True)  # p1_mag - p0_mag
    slice.operate(a=r_rho, b=r_chord_inv, dest=r_rho) # rho = (p1_mag - p0_mag) / chord
    slice.release_register(r_chord_inv)
    check_value(slice, (float(r_p0_mag.value) - float(r_p1_mag.value)) / chord, r_rho, 'rho')
    rho = float(r_rho.value)

    # Calculate sigma ($\sqrt{1 - \rho^2}$)
    r_sigma = slice.reserve_register(name='sigma')
    r_sigma_squared = slice.reserve_register(name='sigma^2')
    r_sigma_inv = slice.reserve_register(name='1/sigma')
    slice.operate(a=r_rho, b=r_rho, c=FF_ONE, dest=r_sigma_squared, negate_product=True) # 1 - rho^2
    inv_sqrt(slice, r_sigma_squared, r_sigma_inv)
    slice.operate(a=r_sigma_squared, b=r_sigma_inv, dest=r_sigma)
    slice.release_register(r_sigma_squared)
    slice.release_register(r_sigma_inv)
    check_value(slice, (1 - rho**2)**0.5, r_sigma, 'sigma')
    sigma = float(r_sigma.value)

    # Recover the values for r_inv_p0_magnitude and r_inv_p1_magnitude
    r_inv_p0_magnitude = slice.reserve_register(name='1/||p0||')
    r_inv_p1_magnitude = slice.reserve_register(name='1/||p1||')
    slice.operate(a=r_p1_mag, b=r_packed_p0_p1_inv, dest=r_inv_p0_magnitude)
    slice.operate(a=r_p0_mag, b=r_packed_p0_p1_inv, dest=r_inv_p1_magnitude)
    slice.release_register(r_packed_p0_p1_inv)
    check_value(slice, 1 / p0_mag, r_inv_p0_magnitude, '1/||p0||')
    check_value(slice, 1 / p1_mag, r_inv_p1_magnitude, '1/||p1||')

    # Prepare values for used to calculate the velocities at p0 and p1
    r_partial_plus_x = slice.reserve_register(name='lambda * y + x')
    r_partial_minus_x = slice.reserve_register(name='lambda * y - x')
    r_partial_xy = slice.reserve_register(name='lambda * x + y')
    slice.operate(a=r_lambda, b=r_y_final, c=r_x_final, dest=r_partial_plus_x)  # lambda * y + x
    slice.operate(a=r_lambda, b=r_y_final, c=r_x_final, dest=r_partial_minus_x, subtract_c=True)  # lambda * y - x
    slice.operate(a=r_lambda, b=r_x_final, c=r_y_final, dest=r_partial_xy) # lambda * x - y
    slice.operate(a=r_partial_xy, b=r_gamma, dest=r_partial_xy)
    slice.operate(a=r_partial_xy, b=r_sigma, dest=r_partial_xy)
    check_value(slice, lambda_val * y_final + x_final, r_partial_plus_x, 'lambda * y + x')
    check_value(slice, lambda_val * y_final - x_final, r_partial_minus_x, 'lambda * y - x')
    check_value(slice, gamma * sigma * (lambda_val * x_final + y_final), r_partial_xy, 'gamma * sigma * (lambda * x + y)')

    # Calculate the velocity components of the first point in polar coordinates
    r_v0_radial = slice.reserve_register(name='v0_radial')
    r_v0_transverse = slice.reserve_register(name='v0_transverse')
    slice.operate(a=r_partial_plus_x, b=r_rho, c=r_partial_minus_x, dest=r_v0_radial, negate_product=True)
    slice.operate(a=r_v0_radial, b=r_gamma, dest=r_v0_radial)
    slice.operate(a=r_v0_radial, b=r_inv_p0_magnitude, dest=r_v0_radial)
    slice.operate(a=r_partial_xy, b=r_inv_p0_magnitude, dest=r_v0_transverse)
    check_value(slice, gamma * ((lambda_val * y_final - x_final) - rho * (lambda_val * y_final + x_final)) / p0_mag, r_v0_radial, 'v0 radial component')
    check_value(slice, gamma * sigma * (lambda_val * x_final + y_final) / p0_mag, r_v0_transverse, 'v0 transverse component')
    v0_radial = float(r_v0_radial.value)
    v0_transverse = float(r_v0_transverse.value)

    # Convert the velocity in polar coordinates to rectangular coordinates
    r_v0_x = slice.reserve_register(name='v0.x')
    r_v0_y = slice.reserve_register(name='v0.y')
    r_v0_mag_squared = slice.reserve_register(name='||v0||^2')
    slice.operate(a=r_v0_radial, b=r_p0xy_hat_x, dest=r_v0_x)
    slice.operate(a=r_v0_transverse, b=r_p0xy_hat_y, c=r_v0_x, dest=r_v0_x, negate_product=True, include_negative_flag_in_product=True)
    slice.operate(a=r_v0_radial, b=r_p0xy_hat_y, dest=r_v0_y)
    slice.operate(a=r_v0_transverse, b=r_p0xy_hat_x, c=r_v0_y, dest=r_v0_y, include_negative_flag_in_product=True)
    slice.operate(a=r_v0_x, b=r_v0_x, dest=r_v0_mag_squared)
    slice.operate(a=r_v0_y, b=r_v0_y, c=r_v0_mag_squared, dest=r_v0_mag_squared)
    check_value(slice, v0_radial * p0xy_hat_x + v0_transverse * p0xy_hat_y * (-1 if not slice.negative_flag else 1), r_v0_x, 'v0.x')
    check_value(slice, v0_radial * p0xy_hat_y + v0_transverse * p0xy_hat_x * (-1 if slice.negative_flag else 1), r_v0_y, 'v0.y')
    v0_x = float(r_v0_x.value)
    v0_y = float(r_v0_y.value)
    check_value(slice, v0_x**2 + v0_y**2, r_v0_mag_squared, '||v0||^2')
    v0_mag_squared = float(r_v0_mag_squared.value)

    # Free up registers used to calculate the velocities at p0
    slice.release_register(r_v0_radial)
    slice.release_register(r_v0_transverse)

    # Calculate the velocity components of the second point in polar coordinates
    r_v1_radial = slice.reserve_register(name='v1_radial')
    r_v1_transverse = slice.reserve_register(name='v1_transverse')
    slice.operate(a=r_partial_plus_x, b=r_rho, c=r_partial_minus_x, dest=r_v1_radial)
    slice.operate(a=r_v1_radial, b=r_gamma, dest=r_v1_radial, negate_product=True)
    slice.operate(a=r_v1_radial, b=r_inv_p1_magnitude, dest=r_v1_radial)
    slice.operate(a=r_partial_xy, b=r_inv_p1_magnitude, dest=r_v1_transverse)
    check_value(slice, -gamma * ((lambda_val * y_final - x_final) + rho * (lambda_val * y_final + x_final)) / p1_mag, r_v1_radial, 'v1 radial component')
    check_value(slice, gamma * sigma * (lambda_val * x_final + y_final) / p1_mag, r_v1_transverse, 'v1 transverse component')
    v1_radial = float(r_v1_radial.value)
    v1_transverse = float(r_v1_transverse.value)

    # Convert the velocity in polar coordinates to rectangular coordinates
    r_v1_x = slice.reserve_register(name='v1.x')
    r_v1_y = slice.reserve_register(name='v1.y')
    r_v1_mag_squared = slice.reserve_register(name='||v1||^2')
    slice.operate(a=r_v1_radial, b=r_p1xy_hat_x, dest=r_v1_x)
    slice.operate(a=r_v1_transverse, b=r_p1xy_hat_y, c=r_v1_x, dest=r_v1_x, negate_product=True, include_negative_flag_in_product=True)
    slice.operate(a=r_v1_radial, b=r_p1xy_hat_y, dest=r_v1_y)
    slice.operate(a=r_v1_transverse, b=r_p1xy_hat_x, c=r_v1_y, dest=r_v1_y, include_negative_flag_in_product=True)
    slice.operate(a=r_v1_x, b=r_v1_x, dest=r_v1_mag_squared)
    slice.operate(a=r_v1_y, b=r_v1_y, c=r_v1_mag_squared, dest=r_v1_mag_squared)
    check_value(slice, v1_radial * p1xy_hat_x + v1_transverse * p1xy_hat_y * (-1 if not slice.negative_flag else 1), r_v1_x, 'v1.x')
    check_value(slice, v1_radial * p1xy_hat_y + v1_transverse * p1xy_hat_x * (-1 if slice.negative_flag else 1), r_v1_y, 'v1.y')
    v1_x = float(r_v1_x.value)
    v1_y = float(r_v1_y.value)
    check_value(slice, v1_x**2 + v1_y**2, r_v1_mag_squared, '||v1||^2')
    v1_mag_squared = float(r_v1_mag_squared.value)

    # Free up registers used to calculate the velocities at p1
    slice.release_register(r_v1_radial)
    slice.release_register(r_v1_transverse)
    slice.release_register(r_partial_minus_x)
    slice.release_register(r_partial_plus_x)
    slice.release_register(r_partial_xy)
    slice.release_register(r_x_final)
    slice.release_register(r_y_final)
    slice.release_register(r_gamma)
    slice.release_register(r_sigma)
    slice.release_register(r_rho)
    slice.release_register(r_lambda)

    # Restore the values for r_p0xy_x and r_p0xy_y
    r_p0xy_x = slice.reserve_register(name='p0xy.x')
    r_p0xy_y = slice.reserve_register(name='p0xy.y')
    slice.operate(a=r_p0xy_hat_x, b=r_p0_mag, dest=r_p0xy_x)
    slice.operate(a=r_p0xy_hat_y, b=r_p0_mag, dest=r_p0xy_y)

    # Calculate partial values used to calculate the eccentricity and semi-major acis at the first point
    r_p0xy_scale = slice.reserve_register(name='scaling factor for p0xy')
    r_v0_scale = slice.reserve_register(name='scaling factor for v0')
    slice.operate(a=r_v0_mag_squared, b=FF_INV_MU, c=r_inv_p0_magnitude, dest=r_p0xy_scale, subtract_c=True)
    slice.operate(a=r_p0xy_x, b=r_v0_x, dest=r_v0_scale)
    slice.operate(a=r_p0xy_y, b=r_v0_y, c=r_v0_scale, dest=r_v0_scale)
    slice.operate(a=r_v0_scale, b=FF_INV_MU, dest=r_v0_scale)
    check_value(slice, v0_mag_squared / MU_KERBIN - 1/p0_mag, r_p0xy_scale, 'p0xy scaling factor')
    check_value(slice, (p0xy_x * v0_x + p0xy_y * v0_y) / MU_KERBIN, r_v0_scale, 'v0 scaling factor')
    p0xy_scale = float(r_p0xy_scale.value)
    v0_scale = float(r_v0_scale.value)

    # Calculate the eccentricity vector at the first point
    r_e0_x = slice.reserve_register(name='e0.x')
    r_e0_y = slice.reserve_register(name='e0.y')
    slice.operate(a=r_p0xy_scale, b=r_p0xy_x, dest=r_e0_x)
    slice.operate(a=r_v0_scale, b=r_v0_x, c=r_e0_x, dest=r_e0_x, negate_product=True)
    slice.operate(a=r_p0xy_scale, b=r_p0xy_y, dest=r_e0_y)
    slice.operate(a=r_v0_scale, b=r_v0_y, c=r_e0_y, dest=r_e0_y, negate_product=True)
    check_value(slice, p0xy_scale * p0xy_x - v0_scale * v0_x, r_e0_x, 'Eccentricity vector x component')
    check_value(slice, p0xy_scale * p0xy_y - v0_scale * v0_y, r_e0_y, 'Eccentricity vector y component')

    # Calculate the semi-major axis at the first point
    r_a0_denom = slice.reserve_register(name='non-inverted a0 denominator')
    r_a0_denom_inv = slice.reserve_register(name='inverted a0 denominator')
    r_a0 = slice.reserve_register(name='a0')
    slice.operate(a=r_p0_mag, b=r_v0_mag_squared, c=FF_TWO_MU, dest=r_a0_denom, negate_product=True)
    check_value(slice, 2 * MU_KERBIN - p0_mag * v0_mag_squared, r_a0_denom, 'a0 denom')
    inv(slice, r_a0_denom, r_a0_denom_inv)
    slice.operate(a=r_p0_mag, b=r_a0_denom_inv, dest=r_a0)
    slice.operate(a=r_a0, b=FF_MU, dest=r_a0)
    check_value(slice, MU_KERBIN * p0_mag / (2 * MU_KERBIN - p0_mag * v0_mag_squared), r_a0, 'Semi major axis')

    # Free up registers
    slice.release_register(r_v0_mag_squared)
    slice.release_register(r_inv_p0_magnitude)
    slice.release_register(r_p0xy_scale)
    slice.release_register(r_v0_scale)
    slice.release_register(r_a0_denom)
    slice.release_register(r_a0_denom_inv)
    slice.release_register(r_p0xy_hat_x)
    slice.release_register(r_p0xy_hat_y)

    # Recover the values for r_p1xy_x and r_p1xy_y
    r_p1xy_x = slice.reserve_register(name='p1xy.x')
    r_p1xy_y = slice.reserve_register(name='p1xy.y')
    slice.operate(a=r_p1xy_hat_x, b=r_p1_mag, dest=r_p1xy_x)
    slice.operate(a=r_p1xy_hat_y, b=r_p1_mag, dest=r_p1xy_y)

    # Calculate partial values used to calculate the eccentricity and semi-major axis at the second point
    r_p1xy_scale = slice.reserve_register(name='scaling factor for p1xy')
    r_v1_scale = slice.reserve_register(name='scaling factor for v1')
    slice.operate(a=r_v1_mag_squared, b=FF_INV_MU, c=r_inv_p1_magnitude, dest=r_p1xy_scale, subtract_c=True)
    slice.operate(a=r_p1xy_x, b=r_v1_x, dest=r_v1_scale)
    slice.operate(a=r_p1xy_y, b=r_v1_y, c=r_v1_scale, dest=r_v1_scale)
    slice.operate(a=r_v1_scale, b=FF_INV_MU, dest=r_v1_scale)
    check_value(slice, v1_mag_squared / MU_KERBIN - 1/p1_mag, r_p1xy_scale, 'p1xy scaling factor')
    check_value(slice, (p1xy_x * v1_x + p1xy_y * v1_y) / MU_KERBIN, r_v1_scale, 'v1 scaling factor')
    p1xy_scale = float(r_p1xy_scale.value)
    v1_scale = float(r_v1_scale.value)

    # Calculate the eccentricity vector at the second point
    r_e1_x = slice.reserve_register(name='e1.x')
    r_e1_y = slice.reserve_register(name='e1.y')
    slice.operate(a=r_p1xy_scale, b=r_p1xy_x, dest=r_e1_x)
    slice.operate(a=r_v1_scale, b=r_v1_x, c=r_e1_x, dest=r_e1_x, negate_product=True)
    slice.operate(a=r_p1xy_scale, b=r_p1xy_y, dest=r_e1_y)
    slice.operate(a=r_v1_scale, b=r_v1_y, c=r_e1_y, dest=r_e1_y, negate_product=True)
    check_value(slice, p1xy_scale * p1xy_x - v1_scale * v1_x, r_e1_x, 'Eccentricity vector x component')
    check_value(slice, p1xy_scale * p1xy_y - v1_scale * v1_y, r_e1_y, 'Eccentricity vector y component')

    # Calculate the semi-major axis at the second point
    r_a1_denom = slice.reserve_register(name='non-inverted a1 denominator')
    r_a1_denom_inv = slice.reserve_register(name='inverted a1 denominator')
    r_a1 = slice.reserve_register(name='a1')
    slice.operate(a=r_p1_mag, b=r_v1_mag_squared, c=FF_TWO_MU, dest=r_a1_denom, negate_product=True)
    check_value(slice, 2 * MU_KERBIN - p1_mag * v1_mag_squared, r_a1_denom, 'a1 denom')
    inv(slice, r_a1_denom, r_a1_denom_inv)
    slice.operate(a=r_p1_mag, b=r_a1_denom_inv, dest=r_a1)
    slice.operate(a=r_a1, b=FF_MU, dest=r_a1)
    check_value(slice, MU_KERBIN * p1_mag / (2 * MU_KERBIN - p1_mag * v1_mag_squared), r_a1, 'Semi major axis')

    # Free up some more registers
    slice.release_register(r_v1_mag_squared)
    slice.release_register(r_inv_p1_magnitude)
    slice.release_register(r_p1xy_scale)
    slice.release_register(r_v1_scale)
    slice.release_register(r_a1_denom)
    slice.release_register(r_a1_denom_inv)
    slice.release_register(r_p1xy_hat_x)
    slice.release_register(r_p1xy_hat_y)

    # Average the e_x, e_y, and a values at p0 and p1 to get the final values
    r_e_x = slice.reserve_register(name='e.x')
    r_e_y = slice.reserve_register(name='e.y')
    slice.operate(a=r_e0_x, b=FF_ONE, c=r_e1_x, dest=r_e_x)
    slice.operate(a=r_e_x, b=FF_HALF, dest=r_e_x)
    slice.operate(a=r_e0_y, b=FF_ONE, c=r_e1_y, dest=r_e_y)
    slice.operate(a=r_e_y, b=FF_HALF, dest=r_e_y)
    slice.operate(a=r_a0, b=FF_ONE, c=r_a1, dest=r_a)
    slice.operate(a=r_a, b=FF_HALF, dest=r_a)
    slice.release_register(r_e0_x)
    slice.release_register(r_e0_y)
    slice.release_register(r_e1_x)
    slice.release_register(r_e1_y)
    slice.release_register(r_a0)
    slice.release_register(r_a1)

    # Find the augment of the periapsis
    atan2(slice, r_e_y, r_e_x, r_augp)
    slice.operate(a=r_augp, b=FF_ONE, c=r_lan, dest=r_augp, subtract_c=True)

    # Find the eccentricity
    r_e_squared = slice.reserve_register(name='e^2')
    r_e_inv = slice.reserve_register(name='1/e')
    slice.operate(a=r_e_x, b=r_e_x, dest=r_e_squared)
    slice.operate(a=r_e_y, b=r_e_y, c=r_e_squared, dest=r_e_squared)
    inv_sqrt(slice, r_e_squared, r_e_inv)
    slice.operate(a=r_e_squared, b=r_e_inv, dest=r_e)
    slice.release_register(r_e_squared)
    slice.release_register(r_e_inv)
    slice.release_register(r_e_x)
    slice.release_register(r_e_y)

    # Find the true anomaly at the first point
    r_pv0_cross = slice.reserve_register(name='r0 x v0')
    r_pv0_dot = slice.reserve_register(name='r0 . v0')
    r_k_sin_nu0 = slice.reserve_register(name='k sin(initial true anomaly)')
    r_k_cos_nu0 = slice.reserve_register(name='k cos(initial true anomaly)')
    slice.operate(a=r_p0xy_x, b=r_v0_y, dest=r_pv0_cross)
    slice.operate(a=r_p0xy_y, b=r_v0_x, c=r_pv0_cross, dest=r_pv0_cross, negate_product=True)
    slice.operate(a=r_p0xy_x, b=r_v0_x, dest=r_pv0_dot)
    slice.operate(a=r_p0xy_y, b=r_v0_y, c=r_pv0_dot, dest=r_pv0_dot)
    check_value(slice, p0xy_x * v0_y - p0xy_y * v0_x, r_pv0_cross, 'r x v')
    check_value(slice, p0xy_x * v0_x + p0xy_y * v0_y, r_pv0_dot, 'r . v')
    slice.operate(a=r_pv0_dot, b=r_pv0_cross, dest=r_k_sin_nu0)
    slice.operate(a=r_pv0_cross, b=r_pv0_cross, dest=r_k_cos_nu0)
    slice.operate(a=r_p0_mag, b=FF_MU, c=r_k_cos_nu0, dest=r_k_cos_nu0, negate_product=True)
    check_value(slice, (p0xy_x * v0_y - p0xy_y * v0_x) * (p0xy_x * v0_x + p0xy_y * v0_y), r_k_sin_nu0, 'k sin(true anomaly)')
    check_value(slice, (p0xy_x * v0_y - p0xy_y * v0_x)**2 - p0_mag * MU_KERBIN, r_k_cos_nu0, 'k cos(true anomaly)')
    atan2(slice, r_k_sin_nu0, r_k_cos_nu0, r_nu_0)
    check_value(slice, np.arctan2((p0xy_x * v0_y - p0xy_y * v0_x) * (p0xy_x * v0_x + p0xy_y * v0_y), (p0xy_x * v0_y - p0xy_y * v0_x)**2 - p0_mag * MU_KERBIN), r_nu_0, 'true anomaly')
    slice.release_register(r_p0xy_x)
    slice.release_register(r_p0xy_y)
    slice.release_register(r_p0_mag)
    slice.release_register(r_pv0_cross)
    slice.release_register(r_pv0_dot)
    slice.release_register(r_k_sin_nu0)
    slice.release_register(r_k_cos_nu0)
    slice.release_register(r_v0_x)
    slice.release_register(r_v0_y)

    # FInd the true anomaly at the second point
    r_pv1_cross = slice.reserve_register(name='r1 x v1')
    r_pv1_dot = slice.reserve_register(name='r1 . v1')
    r_k_sin_nu1 = slice.reserve_register(name='k sin(final true anomaly')
    r_k_cos_nu1 = slice.reserve_register(name='k cos(final true anomaly)')
    slice.operate(a=r_p1xy_x, b=r_v1_y, dest=r_pv1_cross)
    slice.operate(a=r_p1xy_y, b=r_v1_x, c=r_pv1_cross, dest=r_pv1_cross, negate_product=True)
    slice.operate(a=r_p1xy_x, b=r_v1_x, dest=r_pv1_dot)
    slice.operate(a=r_p1xy_y, b=r_v1_y, c=r_pv1_dot, dest=r_pv1_dot)
    check_value(slice, p1xy_x * v1_y - p1xy_y * v1_x, r_pv1_cross, 'r x v')
    check_value(slice, p1xy_x * v1_x + p1xy_y * v1_y, r_pv1_dot, 'r . v')
    slice.operate(a=r_pv1_dot, b=r_pv1_cross, dest=r_k_sin_nu1)
    slice.operate(a=r_pv1_cross, b=r_pv1_cross, dest=r_k_cos_nu1)
    slice.operate(a=r_p1_mag, b=FF_MU, c=r_k_cos_nu1, dest=r_k_cos_nu1, negate_product=True)
    check_value(slice, (p1xy_x * v1_y - p1xy_y * v1_x) * (p1xy_x * v1_x + p1xy_y * v1_y), r_k_sin_nu1, 'k sin(true anomaly)')
    check_value(slice, (p1xy_x * v1_y - p1xy_y * v1_x)**2 - p1_mag * MU_KERBIN, r_k_cos_nu1, 'k cos(true anomaly)')
    atan2(slice, r_k_sin_nu1, r_k_cos_nu1, r_nu_1)
    check_value(slice, np.arctan2((p1xy_x * v1_y - p1xy_y * v1_x) * (p1xy_x * v1_x + p1xy_y * v1_y), (p1xy_x * v1_y - p1xy_y * v1_x)**2 - p1_mag * MU_KERBIN), r_nu_1, 'true anomaly')
    slice.release_register(r_p1xy_x)
    slice.release_register(r_p1xy_y)
    slice.release_register(r_p1_mag)
    slice.release_register(r_pv1_cross)
    slice.release_register(r_pv1_dot)
    slice.release_register(r_k_sin_nu1)
    slice.release_register(r_k_cos_nu1)
    slice.release_register(r_v1_x)
    slice.release_register(r_v1_y)




if __name__ == '__main__':
    slice = Slice()

    # Test sine and cosine
    r_theta = slice.reserve_register(name='theta')
    r_sin = slice.reserve_register(name='sin(theta)')
    r_cos = slice.reserve_register(name='cos(theta)')

    test_thetas = np.linspace(-1.9*np.pi, 1.9*np.pi, 100)

    for theta in test_thetas:
        r_theta.value = FakeFloat(value=theta)
        sin(slice, r_theta, r_sin)
        cos(slice, r_theta, r_cos)
        check_value(slice, np.sin(theta), r_sin, 'sin(theta)')
        check_value(slice, np.cos(theta), r_cos, 'cos(theta)')

    slice.release_register(r_theta)
    slice.release_register(r_sin)
    slice.release_register(r_cos)

    # Test orbit determination

    # The expected values (according to Izzo's w/ double precision and secant approximation)
    expected_a = 827057.289
    expected_e = 0.1828260326
    expected_i = 0.1148697225
    expected_augp = 2.2073390840
    expected_lan = -0.5880026035
    expected_true_anomaly = -0.8326706358

    p0x, p0y, p0z = (FakeFloat(value=i) for i in (500e3, 500e3, 80e3))
    p1x, p1y, p1z = (FakeFloat(value=i) for i in (-600e3, 400e3, 0e3))
    t0, t1 = FakeFloat(value=(0)), FakeFloat(value=500)

    # Load the values
    r_p0x = slice.reserve_register(initial_value=p0x, name='p0.x', lazy=False)
    r_p0y = slice.reserve_register(initial_value=p0y, name='p0.y', lazy=False)
    r_p0z = slice.reserve_register(initial_value=p0z, name='p0.z', lazy=False)
    r_p1x = slice.reserve_register(initial_value=p1x, name='p1.x', lazy=False)
    r_p1y = slice.reserve_register(initial_value=p1y, name='p1.y', lazy=False)
    r_p1z = slice.reserve_register(initial_value=p1z, name='p1.z', lazy=False)
    r_t_initial = slice.reserve_register(initial_value=t0, name='t_0', lazy=False)
    r_t_final = slice.reserve_register(initial_value=t1, name='t_1', lazy=False)

    # Reserve registers for the orbital parameters
    r_a = slice.reserve_register(name='a')
    r_e = slice.reserve_register(name='e')
    r_i = slice.reserve_register(name='inclination')
    r_augp = slice.reserve_register(name='augment of the periapsis')
    r_lan = slice.reserve_register(name='longitude of the ascending node')
    r_nu_0 = slice.reserve_register(name='true anomaly at point 0')
    r_nu_1 = slice.reserve_register(name='true anomaly at point 1')


    determine_orbit(slice, r_p0x, r_p0y, r_p0z, r_p1x, r_p1y, r_p1z, r_t_initial, r_t_final, r_a, r_e, r_i, r_augp, r_lan, r_nu_0, r_nu_1)

    slice.print_registers()

    a_percent_error = abs(float(r_a.value) - expected_a) / abs(expected_a) * 100
    e_percent_error = abs(float(r_e.value) - expected_e) / abs(expected_e) * 100
    i_percent_error = abs(float(r_i.value) - expected_i) / abs(expected_i) * 100
    augp_percent_error = abs(float(r_augp.value) - expected_augp) / abs(expected_augp) * 100
    lan_percent_error = abs(float(r_lan.value) - expected_lan) / abs(expected_lan) * 100
    true_anomaly_percent_error = abs(float(r_nu_0.value) - expected_true_anomaly) / abs(expected_true_anomaly) * 100

    # Print out the orbital information
    print()
    print('Orbital parameters:')
    print(f' Semi-major axis: {float(r_a.value):15.3f}          Eccentricity: {float(r_e.value):15.10f}')
    print(f'     Inclination: {float(r_i.value):15.10f}  Augment of Periapsis: {float(r_augp.value):15.10f}')
    print(f'                        Longitude of the Ascending Node: {float(r_lan.value):15.10f}')
    print(f'                                     True Anomaly at p0: {float(r_nu_0.value):15.10f}')
    print()
    print('Errors:')
    print(f' Semi-major axis: {a_percent_error:8.5f}%          Eccentricity: {e_percent_error:8.5f}%')
    print(f'     Inclination: {i_percent_error:8.5f}%  Augment of Periapsis: {augp_percent_error:8.5f}%')
    print(f'                  Longitude of the Ascending Node: {lan_percent_error:8.5f}%')
    print(f'                               True Anomaly at p0: {true_anomaly_percent_error:8.5f}%')
