
from __future__ import annotations

import numpy as np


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
    def value(self) -> float:
        return float(self)

    def __repr__(self):
        return f'FakeFloat(value={float(self)})'

    def __float__(self):
        return float(self.sign * self.mantissa * np.pow(2.0, self.exponent))


class Register:
    def __init__(self, index: int, name: str, *, value: FakeFloat|None = None, shared_registers: list['Register']|None = None):
        self._index = index
        self._name = name
        self._value = value if value is not None else FakeFloat(value=0.0)
        self._is_valid = shared_registers is None # If this register is shared, it starts as invalid
        self._freed = False
        self._shared_registers = shared_registers if shared_registers is not None else []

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
        return self._index

    @property
    def is_valid(self) -> bool:
        return self._is_valid

    @property
    def is_freed(self) -> bool:
        return self._freed

    @property
    def value(self) -> FakeFloat:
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
        if self._freed is True:
            raise ValueError('Cannot set value of a freed register.')

        for shared_register in self._shared_registers:
            shared_register._is_valid = False

        self._is_valid = True
        self._value = new_value

    @property
    def shared_registers(self) -> list['Register']:
        return self._shared_registers

    def add_shared_register(self, shared_register: 'Register'):
        if shared_register is self:
            raise ValueError('A register cannot be shared with itself.')

        if shared_register not in self._shared_registers:
            self._shared_registers.append(shared_register)

    def remove_shared_register(self, shared_register: 'Register'):
        if shared_register in self._shared_registers:
            self._shared_registers.remove(shared_register)


class Slice:
    def __init__(self):
        self._num_active_registers = 0
        self._register_maps = [[] for _ in range(32)]

    def reserve_register(self, *, name: str, index: int|None = None, initial_value: FakeFloat|None = None) -> Register:
        if index is not None:
            if index < 0 or index >= len(self._register_assignment_counts):
                raise IndexError('Register index out of range.')
            if len(self._register_maps[index]) > 0:
                raise ValueError(f'Register {index} is already reserved.')

            new_register = Register(index=index, name=name, value=initial_value if initial_value is not None else FakeFloat(value=0.0))
            self._register_maps[index].append(new_register)
            self._num_active_registers += 1
            return new_register

        # If no index is provided, find the first free register
        for i in range(len(self._register_maps)):
            if len(self._register_maps[i]) == 0:
                new_register = Register(index=i, name=name, value=initial_value if initial_value is not None else FakeFloat(value=0.0))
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

        new_register = Register(index=index, name=name, value=register.value, shared_registers=shared_registers)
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

    def operate(self, a: FakeFloat|Register, b: FakeFloat|Register,
        c: FakeFloat|Register|None = None, d: FakeFloat|Register|None = None,
        debug: bool = False, dest: Register|None = None, negate_product = False, subtract_c = False) -> FakeFloat:

        if negate_product and subtract_c:
            raise ValueError('Cannot negate product and subtract c at the same time (maybe. I need to read the DSP48E1 documentation over again')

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
