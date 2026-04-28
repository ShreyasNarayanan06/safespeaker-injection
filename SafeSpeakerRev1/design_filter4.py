import numpy as np
from scipy.signal import butter

def float_to_q31(val, scale=1):
    # Clamp and convert float [-1, 1) to Q31 integer
    # scale is applied to the value before conversion
    scaled_val = val / scale
    scaled_val = max(min(scaled_val, 0.9999999995343387), -1.0)
    return int(np.round(scaled_val * (2**31)))

def design_bandpass_q31(lowcut, highcut, fs, order=4, scale=4):
    # 4th-order Butterworth bandpass filter as two biquads
    sos = butter(order, [lowcut, highcut], btype='bandpass', fs=fs, output='sos')

    q31_coeffs = []
    for section in sos:
        b = section[:3]
        a = section[3:]

        # Normalize a0 to 1
        b = b / a[0]
        a = a / a[0]

        # Convert to Q31 with scaling
        b_q31 = [float_to_q31(coeff, scale) for coeff in b]
        a_q31 = [float_to_q31(coeff, scale) for coeff in a[1:]]  # omit a0


        # Store in CMSIS format: [b0, b1, b2, a1, a2]
        q31_coeffs.append((b_q31[0], b_q31[1], b_q31[2], a_q31[0], a_q31[1]))

    return q31_coeffs

def main():
    fs = 16000  # Sampling frequency in Hz
    scale = 4   # Matching postShift=2 in main.c
    bands = [
        (1886, 6012),
        (1423, 7039),
        (606, 6089),
        (2959, 5123),
        (1386, 6366),
        (2029, 7133)
    ]

    for i, (lowcut, highcut) in enumerate(bands):
        coeffs = design_bandpass_q31(lowcut, highcut, fs, scale=scale)
        print(f"\nBand {i+1}: {lowcut}-{highcut} Hz")
        print(f"const q31_t f{i+1}_coeffs[5 * NUM_FILTER_STAGES] = {{")
        for j, section in enumerate(coeffs):
            print(f"    {section[0]}, {section[1]}, {section[2]}, {section[3]}, {section[4]},")
        print("};")

if __name__ == "__main__":
    main()
