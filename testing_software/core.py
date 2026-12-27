from enum import Enum
from functools import total_ordering

import numpy as np


@total_ordering
class FakeFloat:
    def __init__(self, *, value: float|int|None = None,
                        signed_mantissa_bits : int|np.int32|None = None,
                        exponent : int|np.int8|None = None):

        self._raw_bits : np.uint32 = 0

        # If we have an int, convert to a float
        if isinstance(value, int):
            value = float(value)

        if isinstance(value, float):
            self._from_float(value)
            return

        if signed_mantissa_bits is None or exponent is None:
            raise ValueError('Must provide either a float value or both signed_mantissa_bits and exponent.')

        self._raw_bits = (np.uint32(exponent) << 24) | (np.uint32(signed_mantissa_bits) & 0x00FFFFFF)

    def _from_float(self, value: float):
        # First, get the sign and convert to a positive value if necessary
        sign = 1 if value >= 0 else -1
        abs_value = abs(value)

        # Handle zero case
        if abs_value == 0.0:
            self._raw_bits = 0
            return

        # Figure out the exponent using logarithm base 2
        # Our only integer bit will be used for sign, so we want
        # to normalize positive values such that the integer bit
        # will be a zero. Hence, we add 1 to the exponent
        exponent = int(np.floor(np.log2(abs_value))) + 1

        # print(f'expected exponent: {exponent}')

        # Normalize the value to get the mantissa
        # print(abs_value)
        mantissa = (abs_value / np.pow(2.0, exponent)) * (1 << 23)  # Scale to 24 bits
        # print(mantissa)
        mantissa = int(np.round(mantissa)) & 0x00FFFFFF  # Keep only the lower 24 bits

        # Print it in hex for debugging
        # print(f'Value: {value}, {'' if sign > 0 else '-'}0x{mantissa:06x}*2^{exponent}')

        # Convert to twos compliment if the sign is negative
        if sign < 0:
            mantissa = ((mantissa ^ 0x00FFFFFF) + 1) & 0x00FFFFFF  # Keep only the lower 24 bits

        # print(f'    2s compliment: 0x{mantissa:06x}*2^{exponent}')

        self._raw_bits = (exponent << 24) | mantissa

    @property
    def raw_bits(self) -> np.uint32:
        return self._raw_bits

    @property
    def exponent_bits(self) -> np.uint32:
        return (self._raw_bits >> 24) & 0x000000FF

    @property
    def mantissa_bits(self) -> np.uint32:
        return self._raw_bits & 0x00FFFFFF

    @property
    def signed_mantissa_bits(self) -> np.int32:
        bits = np.int32(self.mantissa_bits)

        # If the bit matching 0x00800000 is set make it negative
        if bits & 0x00800000:
            bits = (bits ^ 0x00FFFFFF) + 1  # Invert bits and add 1 for two's complement
            bits = -(bits & 0x00FFFFFF)  # Ensure it's still 24 bits and negative

        return bits

    @property
    def exponent(self) -> np.int8:
        bits = int(self.exponent_bits)

        if bits & 0x00000080:
            bits = (bits ^ 0x000000FF) + 1  # Invert bits and add 1 for two's complement
            bits = -(bits & 0x000000FF)  # Ensure it's still 8 bits and negative

        return np.int8(bits)

    @property
    def mantissa(self) -> np.float32:
        bits = self.mantissa_bits

        # If the MSB is set, the mantissa is negative
        if bits & 0x00800000:
            bits |= 0xFF000000  # Set the upper bits to 1 for negative numbers
            bits ^= 0xFFFFFFFF  # Invert bits for two's complement
            bits += 1  # Add 1 for two's complement

        return np.float32(bits) / (1 << 23)  # Divide by 2^23 to get the fractional value

    @property
    def sign(self) -> np.int8:
        bits = self.mantissa_bits
        return np.int8(-1 if bits & 0x00800000 else 1)

    @property
    def is_negative(self) -> bool:
        bits = self.mantissa_bits
        return (bits & 0x00800000) == 0x00800000

    @property
    def value(self) -> float:
        return float(self)

    @property
    def abs(self) -> FakeFloat:
        mantissa_bits = self.signed_mantissa_bits
        exponent = self.exponent

        if mantissa_bits & 0x00800000:
            mantissa_bits = ((mantissa_bits ^ 0x00FFFFFF) + 1) & 0x00FFFFFF

        return FakeFloat(signed_mantissa_bits=mantissa_bits, exponent=exponent)

    def __repr__(self):
        return f'FakeFloat(value={float(self)})'

    def __float__(self):
        return float(self.sign * self.mantissa * np.pow(2.0, self.exponent))

    def __eq__(self, other) -> bool:
        if not isinstance(other, FakeFloat):
            return NotImplemented
        return self.raw_bits == other.raw_bits

    def __lt__(self, other) -> bool:
        if not isinstance(other, FakeFloat):
            return NotImplemented

        if self.is_negative and not other.is_negative:
            return True
        if not self.is_negative and other.is_negative:
            return False
        if not self.is_negative and not other.is_negative:
            # Both values are positive
            if self.exponent != other.exponent:
                return bool(self.exponent < other.exponent)
            return bool(self.mantissa_bits < other.mantissa_bits)
        if self.is_negative and other.is_negative:
            # Both values are negative
            if self.exponent != other.exponent:
                return bool(self.exponent > other.exponent)
            return bool(self.mantissa_bits < other.mantissa_bits)

        # Theoretically we should never get here
        return NotImplemented


class Register:
    def __init__(self, slice: Slice, index: int | None, name: str, *, value: FakeFloat|None = None, shared_registers: list[Register]|None = None, lazy=False):
        if index is not None and lazy:
            raise ValueError('Can not create a lazy register with a fixed index')

        if value is not None and lazy:
            raise ValueError('Can not create a lazy register with an initial value')

        self._slice = slice
        self._index = index
        self._name = name
        self._value = value if value is not None else FakeFloat(value=0.0)
        self._is_valid = shared_registers is None # If this register is shared, it starts as invalid
        self._freed = False
        self._shared_registers = shared_registers if shared_registers is not None else []
        self._reserved = not lazy

        # Make sure that all the shared registers know about this register
        for shared_register in self._shared_registers:
            shared_register.add_shared_register(self)

    def __repr__(self):
        return f'Register(index={self._index}, name=\'{self._name}\', value={self._value}, is_valid={self._is_valid}, freed={self._freed})'

    def free(self):
        # Remove the register from any shared registers and mark it as freed
        for shared_register in self._shared_registers:
            shared_register.remove_shared_register(self)

        self._freed = True

    @property
    def index(self) -> int:
        if self._index is None:
            raise ValueError(f'Register \'{self}\' is lazy and has not been assigned an index')
        return self._index

    @property
    def is_valid(self) -> bool:
        return self._is_valid

    @property
    def is_freed(self) -> bool:
        return self._freed

    @property
    def value(self) -> FakeFloat:
        if not self._reserved:
            raise ValueError(f'Register \'{self}\' is lazy and has not yet been reserved')

        if self._freed:
            raise ValueError(f'Register \'{self}\' has been freed and cannot be accessed.')

        if not self._is_valid:
            raise ValueError(f'Register \'{self}\' has been overwritten and is no longer valid.')

        return self._value

    @property
    def name(self) -> str:
        return self._name

    @value.setter
    def value(self, new_value: FakeFloat):
        # If this is a lazy register that hasn't been reserved yet, reserve it now
        if not self._reserved:
            if self._slice.free_registers == 0:
                raise RuntimeError('No registers are currently available')

            for i in range(len(self._slice._register_maps)):
                if len(self._slice._register_maps[i]) == 0:
                    self._slice._register_maps[i].append(self)
                    self._slice._num_active_registers += 1
                    self._index = i
                    break

            self._reserved = True


        if self._freed is True:
            raise ValueError('Cannot set value of a freed register.')

        for shared_register in self._shared_registers:
            shared_register._is_valid = False

        self._is_valid = True
        self._value = new_value

    @property
    def shared_registers(self) -> list[Register]:
        return self._shared_registers

    def add_shared_register(self, shared_register: Register):
        if shared_register is self:
            raise ValueError('A register cannot be shared with itself.')

        if shared_register not in self._shared_registers:
            self._shared_registers.append(shared_register)

    def remove_shared_register(self, shared_register: Register):
        if shared_register in self._shared_registers:
            self._shared_registers.remove(shared_register)


class Slice:
    MAX_ITERATIONS: int = 10

    class NegativeFlagOpts(Enum):
        NONE = 0
        NEGATIVE = 1
        SRC_A = 2
        SRC_B = 3

    def __init__(self):
        self._num_iterations = 0
        self._are_iterations_done = False
        self._negative_flag = False
        self._src_a_flag = False
        self._src_b_flag = False
        self._octant_flag = None
        self._num_active_registers = 0
        self._register_maps = [[] for _ in range(32)]

    def reserve_register(self, *, name: str, index: int|None = None, initial_value: FakeFloat|None = None, lazy: bool = True) -> Register:

        if index is not None and lazy:
            raise ValueError('Can not lazily reserve a register at a specific index')

        if initial_value is not None and lazy:
            raise ValueError('Can not lazily reserve a register with an initial value')

        if lazy:
            initial_value = None
        elif initial_value is None:
            initial_value = FakeFloat(value=0.0)

        if index is not None:
            if index < 0 or index >= len(self._register_maps):
                raise IndexError('Register index out of range.')
            if len(self._register_maps[index]) > 0:
                raise ValueError(f'Register {index} is already reserved.')

            new_register = Register(slice=self, index=index, name=name, value=initial_value, lazy=lazy)
            self._register_maps[index].append(new_register)
            self._num_active_registers += 1
            return new_register

        # If lazy allocation is specified, do not assign the register an index until a value is written to it
        if lazy:
            new_register = Register(slice=self, index=None, name=name, value=initial_value, lazy=lazy)
            return new_register

        # If no index is provided, find the first free register
        for i in range(len(self._register_maps)):
            if len(self._register_maps[i]) == 0:
                new_register = Register(slice=self, index=i, name=name, value=initial_value, lazy=lazy)
                self._register_maps[i].append(new_register)
                self._num_active_registers += 1
                return new_register

        print('Slice register mappings:')
        self.print_registers()

        raise RuntimeError('No free registers available.')

    def reuse_register(self, register: Register, name: str) -> Register:
        if register.is_freed:
            raise ValueError('Cannot reuse a freed register.')
        index = register.index
        if index < 0 or index >= len(self._register_maps):
            raise IndexError('Register index out of range.')

        shared_registers = register.shared_registers.copy()
        if register not in shared_registers:
            shared_registers.append(register)

        new_register = Register(slice=self, index=index, name=name, value=register.value, shared_registers=shared_registers, lazy=False)
        self._register_maps[index].append(new_register)

        return new_register

    def release_register(self, register: Register):
        if register.is_freed:
            raise ValueError('Register is already freed.')
        index = register.index
        if index < 0 or index >= len(self._register_maps):
            raise IndexError('Register index out of range.')

        if register not in self._register_maps[index]:
            raise ValueError('Register is not currently reserved at this index.')

        self._register_maps[index].remove(register)

        if len(self._register_maps[index]) < 0:
            raise ValueError('How the heck did you manage this')

        if len(self._register_maps[index]) == 0:
            self._num_active_registers -= 1

        register.free()

    @property
    def are_iterations_done(self) -> bool:
        return self._are_iterations_done

    def reset_iterations(self):
        self._num_iterations = 0
        self._are_iterations_done = False

    def update_iterations(self, r_val: Register, negative_bound: FakeFloat, positive_bound: FakeFloat):
        self._num_iterations += 1

        if self._num_iterations >= Slice.MAX_ITERATIONS:
            self._are_iterations_done = True

        self.set_range_flags(r_val, negative_bound, positive_bound)

        if not(self._src_a_flag or self._src_b_flag):
            self._are_iterations_done = True

    @property
    def free_registers(self) -> int:
        return 32 - self._num_active_registers

    @property
    def active_registers(self) -> int:
        return self._num_active_registers

    def print_registers(self):
        # Print the active registers in a quasi-yaml format
        print(f'\nA total of {self.free_registers} register{'s are' if self.free_registers != 1 else ' is'} free')
        print('Current Register Assignments:')
        for i, regs in enumerate(self._register_maps):
            if len(regs) > 0:
                print(f'  Register {i}:')
                for reg in regs:
                    if reg.is_valid and not reg.is_freed:
                        print(f'    - Name: {reg.name}, Value: {reg.value}, Valid: {reg._is_valid}, Freed: {reg._freed}')
                    else:
                        print(f'    - Name: {reg.name}, Value: N/A, Valid: {reg._is_valid}, Freed: {reg._freed}')

            else:
                print(f'  Register {i}: Free')

    @property
    def negative_flag(self):
        return self._negative_flag

    def set_negative_flag(self, a: Register, flag_opt: NegativeFlagOpts = NegativeFlagOpts.NEGATIVE):
        match flag_opt:
            case Slice.NegativeFlagOpts.NONE:
                raise ValueError('Can not set a value to the NONE flag')
            case Slice.NegativeFlagOpts.NEGATIVE:
                self._negative_flag = float(a.value) < 0
            case Slice.NegativeFlagOpts.SRC_A:
                self._src_a_flag = float(a.value) < 0
            case Slice.NegativeFlagOpts.SRC_B:
                self._src_b_flag = float(a.value) < 0


    # Swaps to values for atan2 based on their octant
    # Source a is the y component, source b is the x component
    def swap_octant(self, src_a: Register, src_b: Register, dest_a: Register, dest_b: Register):
        # First, get the signs of src_a and src_b
        self._src_a_flag = src_a.value.is_negative
        self._src_b_flag = src_b.value.is_negative

        self.operate(a=src_a, b=FakeFloat(value=1.0), dest=dest_a, include_negative_flag_in_product=True, negative_flag_source=Slice.NegativeFlagOpts.SRC_A)
        self.operate(a=src_b, b=FakeFloat(value=1.0), dest=dest_b, include_negative_flag_in_product=True, negative_flag_source=Slice.NegativeFlagOpts.SRC_B)

        is_b_lt_a = dest_b.value < dest_a.value
        cmp_string = ''.join('1' if i else '0' for i  in (self._src_b_flag, self._src_a_flag, is_b_lt_a))

        match cmp_string:
            case '000':
                self._octant_flag = 0
            case '001':
                self._octant_flag = 1
            case '101':
                self._octant_flag = 2
            case '100':
                self._octant_flag = 3
            case '110':
                self._octant_flag = 4
            case '111':
                self._octant_flag = 5
            case '011':
                self._octant_flag = 6
            case '010':
                self._octant_flag = 7


        r_swap_temp = self.reserve_register(name='swap_temp')

        self.move(a=dest_a if self._octant_flag in (0, 3, 4, 7) else dest_b, dest=r_swap_temp)
        self.move(a=dest_a if self._octant_flag in (1, 2, 5, 6) else dest_b, dest=dest_b)
        self.move(a=r_swap_temp, dest=dest_a)

        self.release_register(r_swap_temp)


    def adjust_octant(self, src: Register, dest: Register):
        if self._octant_flag is None:
            raise RuntimeError('Attempting to adjust the octant when no octant has been saved')

        self._src_a_flag = self._octant_flag % 2 == 1
        self._src_b_flag = self._octant_flag >= 4

        r_adjust_reg = self.reserve_register(name='adjust_const')

        match self._octant_flag:
            case 0 | 7:
                r_adjust_reg.value = FakeFloat(value=0.0)
            case 1 | 2 | 5 | 6:
                r_adjust_reg.value = FakeFloat(value=np.pi/2)
            case 3 | 4:
                r_adjust_reg.value = FakeFloat(value=np.pi)

        self.operate(a=src, b=FakeFloat(value=1.0), c=r_adjust_reg, dest=dest, include_negative_flag_in_product=True, negative_flag_source=Slice.NegativeFlagOpts.SRC_A, subtract_c_based_on_flag=True)

        self.release_register(r_adjust_reg)


    def set_gt_lt_flags(self, src_a: Register, src_b: Register):
        self._src_a_flag = src_a.value > src_b.value
        self._src_b_flag = src_b.value > src_a.value


    def set_range_flags(self, value: Register, range_min: FakeFloat, range_max: FakeFloat):
        self._src_a_flag = value.value > range_max
        self._src_b_flag = value.value < range_min


    def move(self, a: Register|FakeFloat, dest: Register):
        if isinstance(a, Register):
            dest.value = a.value
        else:
            dest.value = a


    def operate(self, a: FakeFloat|Register, b: FakeFloat|Register,
        c: FakeFloat|Register|None = None, d: FakeFloat|Register|None = None,
        debug: bool = False, dest: Register|None = None, negate_product: bool = False,
        include_negative_flag_in_product: bool = False, subtract_c: bool = False,
        negative_flag_source: NegativeFlagOpts = NegativeFlagOpts.NEGATIVE,
        subtract_c_based_on_flag: bool = False, subtract_flag_source: NegativeFlagOpts = NegativeFlagOpts.SRC_B) -> FakeFloat:

        if subtract_c and subtract_c_based_on_flag:
            raise ValueError('Can not subtract c based on the value of the flag when always subtracting c')

        if subtract_c_based_on_flag:
            if subtract_flag_source == Slice.NegativeFlagOpts.NONE:
                raise ValueError('Can not subtract c based on the value of the flag when the flag source is NONE')
            elif subtract_flag_source == Slice.NegativeFlagOpts.NEGATIVE:
                raise ValueError('Can not subtract c based on the value of the flag when the flag source is NEGATIVE')
            elif subtract_flag_source == Slice.NegativeFlagOpts.SRC_A:
                subtract_c = self._src_a_flag
            elif subtract_flag_source == Slice.NegativeFlagOpts.SRC_B:
                subtract_c = self._src_b_flag

        if d is not None:
            raise ValueError('Trying to avoid using d for simplicity')

        # If we're using register indexes, fetch them now
        if isinstance(a, Register):
            a = a.value
        if isinstance(b, Register):
            b = b.value
        if isinstance(c, Register):
            c = c.value
        if isinstance(d, Register):
            d = d.value

        if debug:
            if c is None and d is None:
                print(f'Performing operation {float(a)} * {float(b)}')
            elif c is not None and d is None:
                print(f'Performing operation {float(a)} * {float(b)} + {float(c)}')
            elif c is None and d is not None:
                print(f'Performing operation ({float(a)} + {float(d)}) * {float(b)}')
            elif c is not None and d is not None:
                print(f'Performing operation ({float(a)} + {float(d)}) * {float(b)} + {float(c)}')

        #  # # # # --------------- # # # #  #
        # # # # # FABRIC OPERATIONS # # # # #
        #  # # # # --------------- # # # #  #

        # Performs the operations (a + d) * b + c, where c and d are optional. If c and d are not provided, they  are treated as zero
        preadder_exponent = max(a.exponent, d.exponent if d is not None else a.exponent)
        product_exponent = preadder_exponent + b.exponent
        result_exponent = max(product_exponent, c.exponent if c is not None else product_exponent)

        if debug:
            print(f'Exponents: a={a.exponent}, b={b.exponent}, c={c.exponent if c is not None else 'None'}, d={d.exponent if d is not None else 'None'}')

        # Read in the mantissas and convert them to the input types
        a_fixed_sq2_23 = np.int64(a.signed_mantissa_bits)
        b_fixed_sq1_17 = np.int64(b.signed_mantissa_bits) >> 6  # Shift right by 6 to convert from SQ1.23 to SQ1.17
        c_fixed_sq7_40 = np.int64(c.signed_mantissa_bits) << 17 if c is not None else 0 # Shift left by 17 to convert from SQ1.23 to SQ1.40
        d_fixed_sq2_23 = np.int64(d.signed_mantissa_bits) if d is not None else 0

        if debug:
            a_float = (a_fixed_sq2_23 / (1 << 23)) * np.pow(2.0, a.exponent)
            b_float = (b_fixed_sq1_17 / (1 << 17)) * np.pow(2.0, b.exponent)
            c_float = (c_fixed_sq7_40 / (1 << 40)) * np.pow(2.0, c.exponent) if c is not None else 0.0
            d_float = (d_fixed_sq2_23 / (1 << 23)) * np.pow(2.0, d.exponent) if d is not None else 0.0
            print(f'Initial value float equivalents: a={a_float}, b={b_float}, c={c_float}, d={d_float}')

        # Get the decimal places aligned for the additions
        a_shift_amt = preadder_exponent - a.exponent
        b_shift_amt = 0 # We're just never gonna shift b
        c_shift_amt = (product_exponent - c.exponent) if c is not None else 0
        d_shift_amt = (preadder_exponent - d.exponent) if d is not None else 0

        # We can shift c to the left by at most 7 bits before we start losing data. Beyond that point we have to remove
        # precision from the a and d inputs
        if c_shift_amt < -7:
            diff = -7 - c_shift_amt
            a_shift_amt += diff
            d_shift_amt += diff
            preadder_exponent += diff
            product_exponent += diff
            result_exponent -= 7
            c_shift_amt = -7
        elif c_shift_amt < 0:
            result_exponent += c_shift_amt

        if debug:
            print(f'Shift amounts: a={a_shift_amt}, b={b_shift_amt}, c={c_shift_amt}, d={d_shift_amt}')
            print(f'Intermediate exponents: preadder={preadder_exponent}, product={product_exponent}, result={result_exponent}')

        # Shift the mantissas to align them for addition
        a_aligned_sq2_23 = a_fixed_sq2_23 >> a_shift_amt
        b_aligned_sq1_17 = b_fixed_sq1_17 >> b_shift_amt
        d_aligned_sq2_23 = d_fixed_sq2_23 >> d_shift_amt

        if c_shift_amt < 0:
            c_aligned_sq7_40 = c_fixed_sq7_40 << -c_shift_amt
        elif c_shift_amt > 0:
            c_aligned_sq7_40 = c_fixed_sq7_40 >> c_shift_amt
        else:
            c_aligned_sq7_40 = c_fixed_sq7_40

        if debug:
            a_float = (float(a_aligned_sq2_23) / (1 << 23)) * np.pow(2.0, preadder_exponent)
            b_float = (float(b_aligned_sq1_17) / (1 << 17)) * np.pow(2.0, b.exponent)
            c_float = (float(c_aligned_sq7_40) / (1 << 40)) * np.pow(2.0, result_exponent)
            d_float = (float(d_aligned_sq2_23) / (1 << 23)) * np.pow(2.0, preadder_exponent)
            print(f'Aligned value float equivalents: a={a_float:0.10f}, b={b_float:0.10f}, c={c_float:0.10f}, d={d_float:0.10f}')

        #  # # # # ----------------- # # # #  #
        # # # # # DSP SLICE OPERAIONS # # # # #
        #  # # # # ----------------- # # # #  #

        match negative_flag_source:
            case Slice.NegativeFlagOpts.NONE:
                negative_flag = False
            case Slice.NegativeFlagOpts.NEGATIVE:
                negative_flag = self._negative_flag
            case Slice.NegativeFlagOpts.SRC_A:
                negative_flag = self._src_a_flag
            case Slice.NegativeFlagOpts.SRC_B:
                negative_flag = self._src_b_flag

        negate_product = negate_product ^ (include_negative_flag_in_product and negative_flag)

        preadder_sq2_23 = a_aligned_sq2_23 + d_aligned_sq2_23
        product_sq3_40 = preadder_sq2_23 * b_aligned_sq1_17 if not negate_product else -preadder_sq2_23 * b_aligned_sq1_17
        result_sq7_40 = product_sq3_40 + c_aligned_sq7_40 if not subtract_c else product_sq3_40 - c_aligned_sq7_40

        #  # # # # --------------- # # # #  #
        # # # # # FABRIC OPERATIONS # # # # #
        #  # # # # --------------- # # # #  #

        if debug:
            result_int_bits = (result_sq7_40  >> 40) & 0x0000_0000_00FF_FFFF
            result_frac_bits = result_sq7_40 & 0x0000_00FF_FFFF_FFFF
            result_float = (result_sq7_40 / (1 << 40)) * np.pow(2.0, result_exponent)
            print(f'Final result: {result_float} (raw bits: 0x{result_int_bits:06x}.{result_frac_bits:010x}, exponent: {result_exponent})')

        # Normalize the result
        if result_sq7_40 == 0:
            result = FakeFloat(value=0.0)

        else:
            # Find the position of the most significant bit (MSB)
            # This will be the greatest n at which the bit at index n and the bit at index n+1 are different
            # We will use this to determine how much we need to shift the result to normalize it
            msb_position = 46

            while (result_sq7_40 >> msb_position) & 0x3 in [0x0, 0x3] and msb_position > 0:
                msb_position -= 1

            # The format of the output should be SQ1.23, so we need to shift the result such that the MSB is at bit 23
            shift_amount = msb_position - 39

            if debug:
                print(f'Most significant bit was found at position {msb_position}, or an offset of {shift_amount} from the normalized position')

            if shift_amount < 0:
                if debug:
                    print(f'Shifting result left by {-shift_amount} bits to normalize to SQ1.40')
                normalized_result_sq1_40 = result_sq7_40 << -shift_amount
                normalized_exponent = result_exponent + shift_amount

            else:
                if debug:
                    print(f'Shifting result right by {shift_amount} bits to normalize to SQ1.40')
                normalized_result_sq1_40 = result_sq7_40 >> shift_amount
                normalized_exponent = result_exponent + shift_amount

            if debug:
                print(f'Normalized result: 0x{(normalized_result_sq1_40>>40)&0xFFFFFF:06x}.{normalized_result_sq1_40&0xFFFFFFFFFF:010x}*2^{normalized_exponent}')
                float_normalized_result = (float(normalized_result_sq1_40) / (1 << 40)) * np.pow(2.0, normalized_exponent)
                print(f'Normalized result float equivalent: {float_normalized_result}')

            normalized_result_sq1_23 = (normalized_result_sq1_40 >> 17) # Shift right by 17 to convert from SQ1.40 to SQ1.23

            if debug:
                float_normalized_result_sq1_23 = (float(normalized_result_sq1_23) / (1 << 23)) * np.pow(2.0, normalized_exponent)
                nrsq_int_bits = (normalized_result_sq1_23 >> 23) & 0x000000FF
                nrsq_frac_bits = normalized_result_sq1_23 & 0x007FFFFF
                print(f'Normalized result SQ1.23: 0x{nrsq_int_bits:02x}.{nrsq_frac_bits<<1:06x}*2^{normalized_exponent}')
                print(f'SQ1_23 float equivalent: {float_normalized_result_sq1_23}')

            # Create a new FakeFloat with the normalized result
            result = FakeFloat(signed_mantissa_bits=normalized_result_sq1_23, exponent=normalized_exponent)

        if dest is not None:
            if debug:
                print(f'Storing result in register {dest}')
            dest.value = result

        return result


    def raw_add(self, reg1: Register, reg2: Register, dest: Register|None = None) -> np.uint32:
        # Adds the raw values in reg1 and reg2 and stores the result in dest
        # If dest is None, the result will be stored in the first available register
        a = np.int32(reg1.value.raw_bits)
        b = np.int32(reg2.value.raw_bits)

        result = np.uint32(a + b)

        result_ff = FakeFloat(signed_mantissa_bits=result & 0x00FFFFFF, exponent=(result >> 24) & 0xFF)

        if dest is not None:
            dest.value = result_ff

        return result


    def raw_sub(self, reg1: Register, reg2: Register, dest: Register|None = None) -> np.uint32:
        # Subtracts the raw values in reg2 from reg1 and stores the result in dest
        # If dest is None, the result will be stored in the first available register
        a = np.int32(reg1.value.raw_bits)
        b = np.int32(reg2.value.raw_bits)

        result = np.uint32(a - b)

        result_ff = FakeFloat(signed_mantissa_bits=result & 0x00FFFFFF, exponent=(result >> 24) & 0xFF)

        if dest is not None:
           dest.value = result_ff

        return result
