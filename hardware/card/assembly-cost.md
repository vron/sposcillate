# What the card's assembly costs, and what can be saved

Looked up at JLCPCB on 2026-12-30, for revision 2 before the swaps (commit 2fb6905): five boards, two with parts.
Prices are in USD before VAT.

JLCPCB takes 3.09 for each part type that is neither *Basic* nor *Preferred*. 37 of the 54 types are "Extended". Three of them were Preferred and
the four green plugs are soldered by hand, so 30 types paid: 92.70.

**Six part numbers were swapped for ones without the fee, nothing else.** Same footprints, same turns; `gerbers.zip` and `placement.csv` are
byte for byte the ones approved for revision 2. It saves 20.70, or about 26 with 25 % VAT. The swaps were proposed and approved by an independent reviewer on 2026-12-30, with no errors in KiCad's checks, and merged on 2026-12-31.
The part numbers were changed as text, and in `schematic.pdf` the same six were corrected directly in the file, since KiCad was not at hand. `export.py` makes that file again.

**Preferred parts can change, and one did:** on 2026-12-31, D7 to D14 (C64886) had become plain Extended. So 25 types carry the fee now, 77.25, instead of
24. Look at the class again on the day of the order.

| Parts | Before the swap | Class | Fee | Cost for 2 cards | Verdict |
|---|---|---|---|---|---|
| C1, C2 | 470u 63V, C249935 | Extended | 3.09 | 3.34 | Keep. By hand possible after a redraw, but a 470 µF 63 V can with legs is 21.5 mm high and the limit is 22 |
| C3 … C36 (14) | 100n 50V, C14663 | Basic | – | 0.18 | Free already |
| C6 | 2.2u 100V, C577211 | Extended | 3.09 | 0.64 | Keep. Could be the same 4.7 µF 100 V as C43, after a small redraw |
| C7, C29, C30 | 100n 100V, C15725 | Extended | 3.09 | 0.15 | Keep. Fee-free only in size 0805 (C28233), small redraw |
| C8 … C42 (5) | 2.2n 50V, C107082 | Extended | 3.09 | 0.07 | **Swapped** to C1604: same value, voltage, type and size |
| C9 | 3.3n 50V, C1613 | Basic | – | 0.13 | Free already |
| C10 | 56p 50V, C1676 | Extended | 3.09 | 0.11 | **Swapped** to C39148: same value, voltage, type and size |
| C11 … C14 (4) | 10u 10V, C32635 | Extended | 3.09 | 0.52 | **Swapped** to C15850: 25 V instead of 10 V. X5R, rated to 85 °C instead of 125 °C, as C19 already is |
| C19 … C34 (4) | 4.7u 25V, C1779 | Basic | – | 0.39 | Free already |
| C31 | 22n 100V, C313105 | Extended | 3.09 | 0.26 | Keep. Fee-free only for 50 V, and the driver's charge pump needs 100 V |
| C35 … C40 (5) | 470n 25V, C1623 | Basic | – | 0.17 | Free already |
| C43 … C49 (4) | 4.7u 100V, C381466 | Extended | 3.09 | 1.72 | Keep: motor stage |
| C44 … C50 (4) | 1n 100V, C106247 | Extended | 3.09 | 0.12 | Keep: motor stage. Fee-free only for 50 V in this size |
| D1 | SK510C, C108911 | Extended | 3.09 | 0.33 | **Swapped** to C18199190: also 100 V, 5 A, 0.85 V. Leads heat away slightly better |
| D2, D5 | green 48 V / green status, C2297 | Basic | – | 0.33 | Free already |
| D3, D4 | B5819W, C8598 | Basic | – | 0.47 | Free already |
| D6 | 10V 1W, C209597 | Extended | 3.09 | 0.36 | Keep. The fee-free 1 W type (C22395527) gives 375 °C/W, too hot for this place, and lies the other way round |
| D7 … D14 (8) | B5819WS, C64886 | Extended | 3.09 | 0.63 | Keep: motor stage. Was Preferred, and free, on 2026-12-30 |
| F1 | 3A 125V slow, C206913 | Extended | 3.09 | 3.55 | Keep. A 5 x 20 mm holder by hand needs a redraw |
| F2 | 200mA 16V, C70057 | Extended | 3.09 | 0.27 | Keep. No fee-free one |
| J1 | 48 V in, C441204 | Extended | – | 0.14 | No fee. Can be soldered by hand |
| J2 | motor, C441206 | Extended | – | 0.26 | No fee. Can be soldered by hand |
| J3 | height switches, C441177 | Extended | – | 0.42 | No fee. Can be soldered by hand |
| J4 | old driver, C441175 | Extended | – | 0.32 | No fee. Can be soldered by hand |
| J5 | USB-C, C165948 | Extended | 3.09 | 0.37 | Keep: too small for hand soldering |
| L1 | 47u 1.2A, C36414 | Extended | 3.09 | 0.40 | Keep. No fee-free one |
| Q1 | IRLML0100, C53658 | Extended | 3.09 | 1.18 | Keep: overvoltage guard. BSS123 (C7420338) would do, with 170 mA instead of 1.6 A against the needed 76 mA |
| Q2 … Q9 (8) | IRFH5210, C537892 | Extended | 3.09 | 12.88 | Keep: motor stage |
| Q10, Q11, Q12 | BSS138, C40912 | Extended | 3.09 | 0.50 | **Swapped** to C7420339: BSS138 from another maker, same pins, on at 1.6 V at most (was 1.5 V) |
| R1, R14 | 100k, C25803 | Basic | – | 0.03 | Free already |
| R2 | 4.7k, C23162 | Basic | – | 0.03 | Free already |
| R3 … R26 (5) | 2.2k, C4190 | Basic | – | 0.03 | Free already |
| R4 | 205k, C22949 | Extended | 3.09 | 0.03 | Keep: overvoltage guard. 68k with R5 3.3k and R6 200k gives the same limits (54.7 and 53.1 V) |
| R5 … R43 (15) | 10k, C25804 | Basic | – | 0.06 | Free already |
| R6 | 510k, C23192 | Basic | – | 0.03 | Free already |
| R7 … R33 (10) | 1k, C21190 | Basic | – | 0.04 | Free already |
| R9, R10 | 1.5k 2W, C175325 | Extended | 3.09 | 0.48 | Keep: overvoltage guard |
| R11 | 43k, C23172 | Preferred | – | 0.03 | Free already |
| R12 | 200k, C25811 | Basic | – | 0.03 | Free already |
| R13 | 316k, C25814 | Extended | 3.09 | 0.03 | Keep: 5 V converter. 470k with R14 150k gives 4.96 V |
| R18, R19 | 5.1k, C23186 | Basic | – | 0.03 | Free already |
| R39 | 2.2, C22939 | Basic | – | 0.06 | Free already |
| R44 … R47 (4) | 47, C23182 | Basic | – | 0.03 | Free already |
| R48 … R55 (8) | 82, C23255 | Preferred | – | 0.04 | Free already |
| R56, R57 | 75m 3W, C459689 | Extended | 3.09 | 0.45 | Keep: motor stage |
| R58 … R61 (4) | 4.7, C2962736 | Extended | 3.09 | 0.23 | Keep: motor stage. The fee-free ones stand 100 mW, and these get about that |
| SW1, SW2 | BOOT / RESET, C318884 | Basic | – | 0.24 | Free already |
| U1 | LM2903, C57474 | Extended | 3.09 | 0.11 | Keep: overvoltage guard. LM393 is fee-free but only rated to 70 °C |
| U2 | TL431 2.5V, C21235 | Extended | 3.09 | 2.32 | **Swapped** to C3113 (CJ431): also 2.5 V, 1 % or better instead of 2 %. Pins 1 and 2 are swapped, which doesn't matter since the card joins them |
| U3 | LM5164, C2071198 | Extended | 3.09 | 9.43 | Keep: 5 V converter |
| U4 | AP2112K-3.3, C51118 | Extended | 3.09 | 0.77 | Keep. The fee-free XC6206 (C5446) has three legs, small redraw |
| U5 | STM32F072CBT6, C81720 | Extended | 3.09 | 6.73 | Keep: processor |
| U6 | USBLC6-2SC6, C7519 | Extended | 3.09 | 0.83 | Keep. The fee-free SRV05-4 does not join pins 1-6 and 3-4 inside, so USB would be dead without a redraw |
| U7 | TMC5160A-TA, C516354 | Extended | 3.09 | 10.24 | Keep: motor driver |

Cost is calculated from JLCPCB's prices, minimum quantities and waste. The sum, 62.57, is a little above the 61.04 in the real quote.

R58 to R61: each charges and discharges 1 nF twice per switching period, about 0.08 W at 48 V and 35 kHz (assumed), more at 57 V.
