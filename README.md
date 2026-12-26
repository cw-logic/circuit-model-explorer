# Circuit Model Explorer (电路模型探究装置)

![MCU](https://img.shields.io/badge/MCU-MSP430FR2355-blue?style=flat-square)
![Toolchain](https://img.shields.io/badge/IDE-TI%20CCS-red?style=flat-square)
![Algorithm](https://img.shields.io/badge/Algorithm-FFT%20%2B%20IFFT%20(Q15)-orange?style=flat-square)
![Interface](https://img.shields.io/badge/Bus-SPI%20%2F%20UART%20%2F%20Timer-green?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-lightgrey?style=flat-square)

> **基于 MSP430FR2355 的「自主学习 + 波形复现」电路模型探究装置**（对标 2025 年全国大学生电子设计竞赛本科组 **G 题**）。
> 无需外接示波器等测试仪器，装置通过 AD9959 DDS 扫频与片内 12 位 ADC 采集，利用 FFT 在 100 Hz–50 kHz 内自主学习未知电路的幅频特性并辨识滤波类型；随后采集信号源输入，通过**复数频谱增益加权 + IFFT** 推理并重构电路输出波形，经 MCP4922 12 位 DAC 实时输出。整机配陶晶驰串口触摸屏与旋转编码器交互，实测波形复现峰峰值相对误差 **2.1%–6.9%**（题目要求 ≤ 10%），20 kHz 正弦双踪实测 Vpp **1.244 V vs 1.249 V**。
>
> *Built in July 2026 against the official 2025 NUEDC Problem G specification. Full specification PDF included in [`docs/`](docs/problem-statement-2025-nuedc-G.pdf).*

## 📸 Live Demonstration

| 20 kHz Sine Waveform Comparison (Dual-Trace) | Square-Wave Harmonic Synthesis |
|---|---|
| ![Sine Comparison Demo](docs/images/demo-sine-compare.gif) | ![Square Synthesis Demo](docs/images/demo-square-synthesis.gif) |
| Oscilloscope dual-trace: Vpp **1.244 V vs 1.249 V** (20 kHz sine) | 1 kHz, 2 Vpp square input reconstructed via harmonic weighting |

🎬 **Full videos** (edited walkthrough with captions & full bench test recording) are available in **[Releases](https://github.com/cw-logic/circuit-model-explorer/releases)**.

| Hardware Prototype | Oscilloscope Dual-Trace Result | TJC Touch HMI |
|---|---|---|
| ![Hardware](docs/images/hardware-photo.jpg) | ![Scope Compare](docs/images/scope-sine-compare.jpg) | ![HMI](docs/images/hmi-touchscreen.jpg) |

## 🎯 Contest Requirements vs. Measured Results

Problem G asks for two parts: a **known model circuit** $H(s) = \dfrac{5}{10^{-8}s^2 + 3\times10^{-4}s + 1}$ and an **explorer device** that learns an unknown RLC network autonomously and then infers its output waveform **without any feedback from the unknown circuit's output port** during the inference stage.

| Item | Official Requirement (2025 NUEDC Problem G) | Measured Result |
|---|---|---|
| Known model circuit amplitude accuracy (100 Hz–3 kHz) | Relative Vpp error ≤ **10%** vs. $H(s)$ theory | **≤ 2.47%** across all 10 tested frequencies (table in report §5.1) |
| Sine signal generation (DDS) | 100 Hz step, $f_{\max} \ge 1\text{ MHz}$, freq error ≤ **5%**, max Vpp ≥ **3 V** | 100 Hz–1 MHz, frequency error ≤ **0.02%**, Vpp **3.32–3.34 V**, undistorted |
| Known-model output amplitude control (basic 3 & 4) | 100 Hz–3 kHz, target Vpp 1–2 V in 0.1 V steps, error ≤ **5%**, startup < **5 s** | Error **≤ 3.0%** (2.0% at the 1 kHz / 2 V reference point), establishes output well within 5 s |
| Autonomous learning of unknown circuit (advanced 1) | RLC (1 each) circuit, no external instruments, single "Learn" key, finish < **2 min**, display filter type | On-device sweep + classification; correctly identified LP / HP / BP / BS (and all-pass branch in code), 5/5 in self-tests |
| Waveform inference & replication (advanced 2) | Input 1–50 kHz (200 Hz step): sine, square (duty 10–50%), other periodic waves; undistorted, stable on scope; Vpp error ≤ **10%** | Vpp relative error **2.1%–6.9%** across sine/square/triangle tests at 1–50 kHz; scope dual-trace continuously locked & co-frequency |

## 🧠 System Architecture & Algorithm

### Overall Hardware Signal Chain
- **Excitation source**: **AD9959** quad-channel 500 MSPS DDS (25 MHz crystal × 20 internal PLL = 500 MHz SYSCLK, 32-bit frequency tuning word → < 0.12 Hz resolution), driven over software SPI (mode 0).
- **Acquisition**: MSP430FR2355 **on-chip 12-bit ADC12_B** with 2.5 V internal reference, triggered by **Timer_B1** at $f_s = 102.4\text{ kHz}$. Two channels are time-multiplexed (`channel_flag` state machine in `ADC_ISR`): CH-A1 (input/reference $X$) and CH-A2 (model output/reference $Y$), 1024 samples each. DC offset (2048 LSB) removed and shifted left by 3 bits into Q15 format.
- **Signal conditioning**: OPA1612 non-inverting amplifier with 1 µF AC-coupling DC-blocking stage in front of the ADC (circuit schematic in report §3.3).
- **Playback DAC**: **MCP4922** 12-bit dual DAC over hardware **eUSCI_B1 SPI** (12.288 MHz SCLK), fed by a **Timer_B0 CCR0 interrupt at 102.4 kHz** cycling through a 1024-point waveform table.

### 1. Frequency-Domain Sweep & Coherent Grid
Because $f_s = 102.4\text{ kHz}$ and $N = 1024$, the FFT bin spacing is $\Delta f = f_s / N = \mathbf{100\text{ Hz}}$ — **exactly equal to the AD9959 sweep step** (100 Hz to 50 kHz, 500 points). This makes every excitation frequency land directly on an FFT bin.
- Per point, `Accu_Remove_DC` removes integer DC bias before `MAP_msp_fft_fixed_q15` (TI DSPLib).
- `SysFunc_GetGainAtFreq` takes the maximum among `bin-1`, `bin`, `bin+1` to tolerate minor spectral leakage and computes $|H[k]| = |Y[k]| / |X[k]|$, rejecting points where reference input magnitude $< 0.005\text{ V}$ to avoid "noise divided by noise".
- **Fault-tolerant sweep loop**: bounded timeout on every sampling frame; if the ADC peripheral ever stalls (`ADCBUSY` stuck), firmware forces core power-down (`~ADCON`), re-runs full `ADC_Init()` and retries that exact frequency point without skipping.

### 2. Automatic Filter Classification (`Filter_Classify` + `HCurve_FillInvalid`)
- `HCurve_FillInvalid` first repairs missing/invalid frequency points using **head/tail constant extrapolation and interior linear interpolation**.
- `Filter_Classify` computes the -3 dB threshold ($0.7071 \times H_{\max}$) and averages 4 edge bins at both spectrum ends for noise immunity:
  - Low edge in passband only → **Low-pass**
  - High edge in passband only → **High-pass**
  - Both edges below threshold → **Band-pass** (locates lower/upper -3 dB cutoffs `fc1`, `fc2`)
  - Both edges in passband → checks mid-band valley depth: dip $> 10\text{ dB}$ ($H_{\min} < 0.3 H_{\max}$) → **Band-stop**, otherwise **All-pass** branch (also wired to GBK display strings on the touch screen).

### 3. Complex-Spectrum Weighting + IFFT Waveform Reconstruction
The firmware goes beyond simple amplitude-only harmonic summation: it operates directly in the **complex frequency domain** so the input signal's harmonic phase relationships are retained.
1. Samples 1024 points of the input signal from the signal generator (reference ADC channel) and runs a 1024-point real FFT.
2. `Spectrum_ApplyGain` scales every complex bin `re[k] + j·im[k]` by the learned model gain $|H[k]|$ from the sweep table (and its conjugate mirror for negative frequencies). A conservative **spectrum block-scaling factor** bounds the summed magnitude so time-domain peaks stay ≤ 0.9 full-scale and **never saturate Q15**.
3. `Spectrum_ToWaveform` calls **`msp_cmplx_ifft_auto_q15`** (1024-point complex IFFT from TI DSPLib) to synthesize the output time-domain waveform, applies amplitude restoration, and writes 12-bit DAC codes (`dac_table`).
4. Timer_B0 interrupts at **102.4 kHz — the exact same clock source and rate as ADC sampling** — stream `dac_table` to the MCP4922 DAC. Equal sampling and playback rates mean the output period matches the input period **1:1 without frequency scaling** (and the fundamental rate is $f_s / 1024 = 100\text{ Hz}$ per table cycle, naturally reproducing the original input frequency).
5. `TB0_CCR0_ISR` triggers a fresh input capture and rebuild every **5 seconds** (`CHECK_PERIOD = 512000` DAC ticks) so slow generator changes are tracked automatically.

### 4. Square-Wave Recognition & Relay Filter Bypass
- `Square_Detect` classifies reconstructed DAC tables by **plateau clustering**: two-cluster mean levels, plateau band ratio (±25% absorbs Gibbs overshoot), transition-sample fraction (< 10%), and duty-cycle quantization onto the **10%–50% / 5% grid**.
- `Relay_Update` drives a relay on **P4.0** (with a 2-consecutive-frame hysteresis/debounce counter) to bypass the analog low-pass filter when a square wave is detected, preventing high-frequency harmonic roll-off from rounding square edges.

### 5. Memory & Clock Management on FRAM-Based MCU
- External **24.576 MHz crystal (XT1)** on P2.6/P2.7 locks the FLL to 24.576 MHz with **2 FRAM wait states** (`FRCTL0 = FRCTLPW | NWAITS_2`).
- Total signal/FFT buffers (~16 KB: dual 1024-sample capture buffers, magnitude arrays, system transfer table `sys_h_mag`, complex IFFT buffer, DAC table) are placed via `#pragma DATA_SECTION(..., "my_data")` into **FRAM** in the custom linker script `lnk_msp430fr2355.cmd` — preserving the device's limited **4 KB SRAM** for stack and runtime.

## 🔌 Pin Map & Peripheral Interfaces

| Module / Function | Peripheral | MCU Pins & Configuration |
|---|---|---|
| AD9959 DDS (sweep excitation) | Software SPI (mode 0) | P5.4 `CS`, P5.0 `SCK`, P5.1 `SD0`, P5.2 `IO_UPDATE`, P5.3 `RESET` (CH1 selected, `ad9959_set_freq(1, ...)` / `ad9959_set_amp_mv(1, ...)`) |
| ADC input X (reference / input capture) | ADC12_B channel A1 | P1.1, 2.5 V internal VREF, Timer_B1.1 hardware trigger @ 102.4 kHz |
| ADC input Y (unknown model output) | ADC12_B channel A2 | P1.2, switched via `ADCMCTL0` after channel-X buffer fills |
| MCP4922 DAC | eUSCI_B1 SPI master | P4.4 `CS/LDAC` (GPIO), P4.5 `UCB1CLK`, P4.6 `UCB1SIMO`; SCLK = SMCLK / 2 = 12.288 MHz |
| LPF bypass relay | GPIO output | P4.0 (`Relay_Update`: `1` = bypass LPF for square waves) |
| TJC (陶晶驰) touch screen | eUSCI_A0 UART | P1.6 `TX`, P1.7 `RX`, **38400 8N1** (OS16 oversampling) |
| EC11 rotary encoder | GPIO interrupt + direction | P1.3 phase A (edge IRQ), P2.4 phase B (direction read), P1.4 push button (toggles freq/amp adjust) |
| External crystal | XT1 | P2.6 / P2.7 (24.576 MHz) |

### Touch Screen Serial Protocol (`UART_ISR`)
- **MCU → Screen**: standard TJC ASCII instruction strings terminated with three `0xFF` bytes (e.g., `t1.txt="..."`, `t2.txt="..."`). Chinese status strings are encoded in **GBK** (`低通滤波器`, `学习中...`, etc.) to match the TJC character encoding.
- **Screen → MCU**: 6-byte fixed-length state machine frames:

| Frame Header | Payload | Tail | Function |
|---|---|---|---|
| `0xAB` | — (single byte) | — | Start autonomous sweep & modeling (`CMD_LEARN`, also triggered by the dedicated Learn button on screen) |
| `0xCE` | — (single byte) | — | Reset system to basic DDS output mode (`RESTART_BASIC`) |
| `0xFE` | 4-byte little-endian `int32` (Hz) | `0xBC` | Set AD9959 output frequency (direct integer, step 100 Hz) |
| `0xEF` | 4-byte little-endian `int32` | `0xBC` | Set AD9959 output amplitude (`g_amp_raw / 8.0f` in mV, mapped to DAC amplitude multiplier word) |

> Framing note: data bytes are delimited by **counting 4 bytes** rather than scanning for byte values, preventing false frame-tail matches when a 4-byte payload happens to contain `0xBC` or `0xAB`.

## 📂 Repository Layout

```
├── firmware/                           # Complete TI CCS project for MSP430FR2355 (import-ready)
│   ├── main.c                          # Main state machine, ADC/DAC/UART ISRs, sweep, classify, IFFT, square detect
│   ├── ad9959.c / .h                   # AD9959 4-ch DDS driver (software SPI, 500 MHz PLL, FTW/POW/ACR registers)
│   ├── adc12.c / .h                    # On-chip 12-bit ADC12_B + Timer_B1 trigger config, comparator/Timer_B2 capture helpers
│   ├── spi.c / .h                      # Hardware SPI (UCB1), MCP4922 12-bit DAC write/update, TLC5615 support
│   ├── uart.c / .h                     # eUSCI_A0 UART driver (38400 baud)
│   ├── rotary_encoder.c / .h           # EC11 rotary encoder GPIO setup
│   ├── basic_function.c / .h           # Clock/FLL switching (incl. 24.576 MHz XT1 lock), software trim, delays, GPIO init
│   ├── lnk_msp430fr2355.cmd            # Linker script (custom my_data section placed in FRAM)
│   ├── DSPLib*.h, msp_*_q15.c          # Bundled TI MSP430 DSPLib headers & Q15 FFT/IFFT library sources
│   ├── targetConfigs/MSP430FR2355.ccxml # Debug probe target configuration (XDS110 / MSP430FR2355)
│   └── .project / .cproject / .ccsproject  # CCS project files
└── docs/
    ├── problem-statement-2025-nuedc-G.pdf   # Official 3-page contest problem & grading rubric
    ├── design-report.pdf / .docx            # 14-page system design report (schemes, math, circuits, test tables)
    ├── engineering-notes-fft-measurement.docx  # Deep engineering notes on FFT frequency response measurement
    └── images/                              # Architecture diagrams, circuit schematics, photos & demo GIFs
```

### Architecture & Circuit Diagrams (from Design Report)

| System Block Diagram | Firmware Flowchart |
|---|---|
| ![Architecture](docs/images/system-architecture.png) | ![Flowchart](docs/images/software-flowchart.png) |

| Known Model Circuit (Two-Stage Active RC, NE5532) | Conditioning Amplifier (OPA1612, AC-Coupled) |
|---|---|
| ![Known Model](docs/images/known-model-circuit.png) | ![Conditioning](docs/images/conditioning-amp.png) |

The **known model circuit** $H(s) = \frac{5}{10^{-8}s^2 + 3\times10^{-4}s + 1}$ is overdamped ($\zeta = 1.5$, poles $p_1 = -3820$, $p_2 = -26180$, corner frequencies $\approx 608\text{ Hz}$ and $\approx 4.17\text{ kHz}$) and implemented with two cascaded **inverting first-order active RC stages** around NE5532 op-amps (±15 V supply): stage 1 with $R_1=524\,\Omega$, $R_2=2.62\text{ k}\Omega$, $C_1=100\text{ nF}$ (gain ≈ −5), and stage 2 unity-gain inverting stage with $R_3=R_4=3.82\text{ k}\Omega$, $C_2=10\text{ nF}$ (so the two phase inversions cancel and DC gain = +5). This avoids the component-sensitivity of Sallen-Key biquad structures.

## 🛠 Building & Flashing (TI Code Composer Studio)

1. **Prerequisites**: Code Composer Studio (CCS 12.x / CCS Theia) with TI MSP430 compiler installed.
2. **Import project**: `File → Import → Code Composer Studio → CCS Projects` → select the `firmware/` directory in this repo → finish. (Project name inside `.project` is `6.Circuit_Model_Explorer`; all source files are flat inside `firmware/` with relative paths and no hard-coded local paths.)
3. **Hardware**: MSP430FR2355 LaunchPad / target board connected via XDS110 (configuration `firmware/targetConfigs/MSP430FR2355.ccxml` included), external 24.576 MHz crystal on XT1 (`P2.6`/`P2.7`) required for the exact 24.576 MHz clock lock.
4. **Build & Debug**: Click Build (🔨) then Debug / Flash (🐞). Clean `Debug/` artifacts are intentionally excluded from Git; CCS regenerates them on build.

> **Firmware architecture note**: `main.c` calls `MAP_msp_fft_fixed_q15` (ROM-resident DSPLib FFT via the TI Memory Allocation `MAP_` layer) and links `msp_cmplx_ifft_auto_q15` from the bundled DSPLib `.c` sources (as confirmed in the CCS link map), so all library dependencies needed for building are included in `firmware/`.

## 📚 Design Report & Engineering Notes

- **[Design Report (`docs/design-report.pdf`)](docs/design-report.pdf)** — Full scheme trade-offs (on-chip ADC12 vs. AD7606, DFT vs. FFT, MCP4922 vs. AD9959), transfer-function pole decomposition, circuit schematics, software flowchart and complete measurement tables.
- **[Engineering Notes: FFT Frequency Response Measurement (`docs/engineering-notes-fft-measurement.docx`)](docs/engineering-notes-fft-measurement.docx)** — Personal technical Q&A notes (14k+ characters) covering coherent sampling ($f_0 = M \cdot f_s / N$), leakage & windowing trade-offs, AD7606 BUSY/SPI timing budgets and RX-overrun byte-shift debugging, LEA RAM vs. FRAM buffer placement and DSPLib alignment macros, $H_1$ cross-spectral averaging and Goertzel alternatives.
  - *Note*: The notes also document an exploratory **AD7606 dual-channel synchronous ADC** front-end stage (hence AD7606 content in those notes and stale build remnants in the original local workspace). The final firmware in `firmware/` deliberately settled on the **MSP430 on-chip 12-bit ADC12_B** to reduce cost, BOM and power, as justified in report §1.1.

## 👤 Contributions & Credits

- **Caiwei Zhao (赵才威) — Project Leader (项目负责人)**
  - Overall system architecture, module partitioning and full-process coordination of sweep modeling, waveform reconstruction and system identification.
  - MSP430 embedded firmware in C: AD9959 DDS excitation over SPI (`100 Hz–50 kHz`, `100 Hz` step), Timer_B1-triggered ADC12 capture & Q15 preprocessing, FFT amplitude-spectrum extraction and automatic filter-type classification.
  - Complex spectrum gain-weighting + IFFT waveform synthesis and MCP4922 DAC playback via hardware SPI, including DC-offset removal and relative error validation (`≤ 10%`, typically 2–7%).
  - Derived poles / corner frequencies of the known model $H(s)$ to design the two-stage RC active filter circuit and verified reproduction accuracy with an oscilloscope.
  - Led multi-modal verification and team integration during project training.
- **Context**: Developed as a team-based electronic design engineering project (2026.07) implementing the official 2025 NUEDC Problem G specification. Repository organized, cleaned and documented for open source by **Caiwei Zhao**.

## 📄 License & Third-Party Notices

- Project firmware, scripts and original documentation are released under the **MIT License** (see [`LICENSE`](LICENSE)).
- TI **DSPLib** files (`firmware/DSPLib*.h` and `firmware/msp_*_q15.c`) are © Texas Instruments Incorporated and retain their original license/copyright headers.
- The official contest problem statement (`docs/problem-statement-2025-nuedc-G.pdf`) is a public competition document, © its organizing committee (NUEDC).
