#include "dtc_lookup.h"
#include <stdio.h>

typedef struct {
    uint16_t code;
    const char *desc;
} dtc_entry_t;

/* Compact offline table focused on VW/Audi Mk5 2.0T FSI (BPY / MED9.1) + generic SAE OBD-II.
 * Top 2 bits: 00=P, 01=C, 10=B, 11=U. Example: P0113 -> 0x0113, U0121 -> 0xC121. */
static const dtc_entry_t DTC_TABLE[] = {
    /* Camshaft timing / VVT */
    { 0x0010, "Camshaft Pos Actuator (N205): Open/Circuit" },
    { 0x0011, "Camshaft Timing (Bank 1): Over-Advanced" },
    { 0x0012, "Camshaft Timing (Bank 1): Over-Retarded" },
    { 0x0016, "Crank/Cam Correlation (G28/G40): Implausible" },

    /* O2 / Lambda sensors & heaters */
    { 0x0030, "O2 Sensor B1S1 Heater: Circuit" },
    { 0x0031, "O2 Sensor B1S1 Heater: Low/Short GND" },
    { 0x0032, "O2 Sensor B1S1 Heater: High/Short B+" },
    { 0x0033, "Diverter Valve (N249): Open/Circuit" },
    { 0x0034, "Diverter Valve (N249): Low/Short GND" },
    { 0x0035, "Diverter Valve (N249): High/Short B+" },
    { 0x0036, "O2 Sensor B1S2 Heater: Circuit" },
    { 0x0037, "O2 Sensor B1S2 Heater: Low/Short GND" },
    { 0x0038, "O2 Sensor B1S2 Heater: High/Short B+" },

    /* Fuel pressure / HPFP / LPFP */
    { 0x0087, "Fuel Rail Pressure: Too Low (check cam follower/HPFP)" },
    { 0x0088, "Fuel Rail Pressure: Too High" },
    { 0x0089, "Fuel Pressure Regulator (N276): Performance" },
    { 0x0190, "Fuel Rail Pressure Sensor (G247): Circuit" },
    { 0x0191, "Fuel Rail Pressure Sensor (G247): Range/Perf" },
    { 0x0192, "Fuel Rail Pressure Sensor (G247): Low/Short GND" },
    { 0x0193, "Fuel Rail Pressure Sensor (G247): High/Short B+" },
    { 0x0251, "Fuel Pressure Regulator (N276): Malfunction" },
    { 0x025A, "Fuel Pump Control Module (J538): Open" },
    { 0x0627, "Fuel Pump Relay/Control: Open" },
    { 0x0628, "Fuel Pump Relay/Control: Low" },
    { 0x2293, "Fuel Pressure Regulator 2 (N276): Mech" },
    { 0x2294, "Fuel Pressure Regulator (N276): Open" },
    { 0x2295, "Fuel Pressure Regulator (N276): Short GND" },
    { 0x2296, "Fuel Pressure Regulator (N276): Short B+" },
    { 0x310B, "Low Fuel Pressure Reg: Outside Spec" },
    { 0x310C, "Low Fuel Pressure Reg: Short GND" },

    /* MAF / IAT / Coolant / Throttle / Fuel Trim */
    { 0x0100, "MAF Sensor (G70): Circuit" },
    { 0x0101, "MAF Sensor (G70): Range/Performance" },
    { 0x0102, "MAF Sensor (G70): Signal Too Low" },
    { 0x0103, "MAF Sensor (G70): Signal Too High" },
    { 0x0104, "MAF Sensor (G70): Intermittent" },
    { 0x0106, "MAP Sensor (G31): Range/Performance" },
    { 0x0107, "MAP Sensor (G31): Signal Too Low" },
    { 0x0108, "MAP Sensor (G31): Signal Too High" },
    { 0x0110, "IAT Sensor (G42): Circuit" },
    { 0x0111, "IAT Sensor (G42): Range/Performance" },
    { 0x0112, "IAT Sensor (G42): Signal Too Low" },
    { 0x0113, "IAT Sensor (G42): Signal Too High (open/unplugged)" },
    { 0x0115, "Coolant Temp Sensor (G62): Circuit" },
    { 0x0116, "Coolant Temp Sensor (G62): Range/Performance" },
    { 0x0117, "Coolant Temp Sensor (G62): Signal Too Low" },
    { 0x0118, "Coolant Temp Sensor (G62): Signal Too High (open)" },
    { 0x0120, "TPS Sensor A (G187): Circuit" },
    { 0x0121, "TPS Sensor A (G187): Range/Performance" },
    { 0x0122, "TPS Sensor A (G187): Signal Too Low" },
    { 0x0123, "TPS Sensor A (G187): Signal Too High" },
    { 0x0128, "Coolant Thermostat: Below Reg Temp" },
    { 0x0130, "O2 Sensor B1S1: Circuit" },
    { 0x0131, "O2 Sensor B1S1: Low Voltage" },
    { 0x0132, "O2 Sensor B1S1: High Voltage" },
    { 0x0133, "O2 Sensor B1S1: Slow Response" },
    { 0x0134, "O2 Sensor B1S1: No Activity" },
    { 0x0136, "O2 Sensor B1S2: Circuit" },
    { 0x0139, "O2 Sensor B1S2: Slow Response" },
    { 0x0140, "O2 Sensor B1S2: No Activity" },
    { 0x0141, "O2 Sensor B1S2 Heater: Malfunction" },
    { 0x0171, "System Too Lean (Bank 1 — vacuum/PCV/MAF leak)" },
    { 0x0172, "System Too Rich (Bank 1)" },
    { 0x0220, "TPS Sensor B (G188): Circuit" },
    { 0x0221, "TPS Sensor B (G188): Range/Performance" },
    { 0x0222, "TPS Sensor B (G188): Signal Too Low" },
    { 0x0223, "TPS Sensor B (G188): Signal Too High" },

    /* Injectors */
    { 0x0201, "Injector Cyl 1 (N30): Open/Circuit" },
    { 0x0202, "Injector Cyl 2 (N31): Open/Circuit" },
    { 0x0203, "Injector Cyl 3 (N32): Open/Circuit" },
    { 0x0204, "Injector Cyl 4 (N33): Open/Circuit" },
    { 0x0261, "Injector Cyl 1 (N30): Low/Short GND" },
    { 0x0262, "Injector Cyl 1 (N30): High/Short B+" },
    { 0x0264, "Injector Cyl 2 (N31): Low/Short GND" },
    { 0x0265, "Injector Cyl 2 (N31): High/Short B+" },
    { 0x0267, "Injector Cyl 3 (N32): Low/Short GND" },
    { 0x0268, "Injector Cyl 3 (N32): High/Short B+" },
    { 0x0270, "Injector Cyl 4 (N33): Low/Short GND" },
    { 0x0271, "Injector Cyl 4 (N33): High/Short B+" },

    /* Turbo / Boost / N75 */
    { 0x0234, "Turbo Overboost Condition" },
    { 0x0236, "Boost Sensor (G31): Range/Performance" },
    { 0x0237, "Boost Sensor (G31): Signal Too Low" },
    { 0x0238, "Boost Sensor (G31): Signal Too High (open)" },
    { 0x0243, "Wastegate N75 Valve: Open/Circuit" },
    { 0x0244, "Wastegate N75 Valve: Range/Performance" },
    { 0x0245, "Wastegate N75 Valve: Low/Short GND" },
    { 0x0246, "Wastegate N75 Valve: High/Short B+" },
    { 0x0299, "Turbo Underboost (boost/DV/PCV leak)" },
    { 0x1297, "Boost Leak: Turbo-to-Throttle Pressure Drop" },
    { 0x2261, "Diverter Valve (N249): Mechanical Malfunction" },

    /* Ignition / Misfire / Speed / Knock / Cam / Crank */
    { 0x0300, "Random/Multiple Cylinder Misfire" },
    { 0x0301, "Cylinder 1 Misfire" },
    { 0x0302, "Cylinder 2 Misfire" },
    { 0x0303, "Cylinder 3 Misfire" },
    { 0x0304, "Cylinder 4 Misfire" },
    { 0x0321, "Engine Speed Sensor (G28): Implausible" },
    { 0x0322, "Engine Speed Sensor (G28): No Signal" },
    { 0x0326, "Knock Sensor 1 (G61): Range/Performance" },
    { 0x0327, "Knock Sensor 1 (G61): Signal Too Low" },
    { 0x0328, "Knock Sensor 1 (G61): Signal Too High" },
    { 0x0332, "Knock Sensor 2 (G66): Signal Too Low" },
    { 0x0340, "Cam Position Sensor (G40): Circuit" },
    { 0x0341, "Cam Position Sensor (G40): Implausible" },
    { 0x0342, "Cam Position Sensor (G40): Signal Too Low" },
    { 0x0343, "Cam Position Sensor (G40): Signal Too High" },
    { 0x0351, "Ignition Coil 1 (N70): Primary/Sec Circuit" },
    { 0x0352, "Ignition Coil 2 (N127): Primary/Sec Circuit" },
    { 0x0353, "Ignition Coil 3 (N291): Primary/Sec Circuit" },
    { 0x0354, "Ignition Coil 4 (N292): Primary/Sec Circuit" },

    /* Cat / EVAP */
    { 0x0420, "Catalyst Efficiency Below Threshold (B1)" },
    { 0x0441, "EVAP Purge Flow Incorrect (N80)" },
    { 0x0442, "EVAP System: Small Leak" },
    { 0x0444, "EVAP Purge Valve (N80): Open/Circuit" },
    { 0x0455, "EVAP System: Gross Leak" },
    { 0x0456, "EVAP System: Very Small Leak" },
    { 0x0458, "EVAP Purge Valve (N80): Low/Short GND" },
    { 0x0459, "EVAP Purge Valve (N80): High/Short B+" },

    /* Speed / Idle / Voltage / ECU / Pedal */
    { 0x0501, "Vehicle Speed Sensor: Range/Performance" },
    { 0x0506, "Idle RPM Lower Than Expected" },
    { 0x0507, "Idle RPM Higher Than Expected (vacuum leak)" },
    { 0x0562, "System Voltage Low" },
    { 0x0563, "System Voltage High" },
    { 0x0571, "Brake Light Switch (F): Implausible" },
    { 0x0601, "ECU Internal Checksum Error" },
    { 0x0606, "ECU Processor Fault" },
    { 0x0638, "Throttle Actuator (J338): Range/Performance" },
    { 0x0642, "Sensor Ref Voltage A (5V): Low" },
    { 0x0643, "Sensor Ref Voltage A (5V): High" },
    { 0x0651, "Sensor Ref Voltage B (5V): Open" },
    { 0x0685, "ECM Power Relay (J271): Open" },
    { 0x0686, "ECM Power Relay (J271): Short GND" },
    { 0x0687, "ECM Power Relay (J271): Short B+" },
    { 0x0688, "ECM Power Relay Sense: Open" },
    { 0x0691, "Radiator Fan 1 Control: Low" },
    { 0x0693, "Radiator Fan 2 Control: Low" },

    /* Intake Runner Flaps / Throttle / Pedal / Baro */
    { 0x2004, "Intake Runner Flap (B1): Stuck Open" },
    { 0x2006, "Intake Runner Flap (B1): Stuck Closed" },
    { 0x2008, "Intake Runner Flap Motor (V157): Open" },
    { 0x2009, "Intake Runner Flap Motor (V157): Short GND" },
    { 0x2010, "Intake Runner Flap Motor (V157): Short B+" },
    { 0x2015, "Intake Runner Flap Sensor (G336): Implausible" },
    { 0x2096, "Post-Cat Fuel Trim: Too Lean (B1)" },
    { 0x2097, "Post-Cat Fuel Trim: Too Rich (B1)" },
    { 0x2101, "Throttle Actuator (J338): Motor Range/Perf" },
    { 0x2106, "Throttle Actuator: Forced Limited Power" },
    { 0x2122, "Accel Pedal Sensor 1 (G79): Low" },
    { 0x2123, "Accel Pedal Sensor 1 (G79): High" },
    { 0x2127, "Accel Pedal Sensor 2 (G185): Low" },
    { 0x2128, "Accel Pedal Sensor 2 (G185): High" },
    { 0x2135, "TPS A/B Voltage Correlation" },
    { 0x2138, "Accel Pedal G79/G185 Correlation" },
    { 0x2177, "System Too Lean Off Idle (B1)" },
    { 0x2178, "System Too Rich Off Idle (B1)" },
    { 0x2181, "Cooling System Performance" },
    { 0x2187, "System Too Lean at Idle (B1 — PCV/rear main)" },
    { 0x2188, "System Too Rich at Idle (B1)" },
    { 0x2227, "Barometric Pressure Sensor: Range/Perf" },
    { 0x2228, "Barometric Pressure Sensor: Low" },
    { 0x2229, "Barometric Pressure Sensor: High" },
    { 0x2237, "O2 Sensor B1S1 Pumping Current: Open" },
    { 0x2243, "O2 Sensor B1S1 Ref Voltage: Open" },
    { 0x2251, "O2 Sensor B1S1 Negative Current: Open" },
    { 0x2270, "O2 Sensor B1S2: Stuck Lean" },
    { 0x2271, "O2 Sensor B1S2: Stuck Rich" },
    { 0x3137, "Intake Flap Basic Setting Not Completed" },
    { 0x3138, "Intake Flap Control Deviation" },

    /* CAN / Module communication (U-codes -> top 2 bits = 11 -> 0xC000+) */
    { 0xC100, "Lost Comm w/ ECM/PCM" },
    { 0xC101, "Lost Comm w/ TCM (DSG)" },
    { 0xC121, "Lost Comm w/ ABS (MK60)" },
    { 0xC140, "Lost Comm w/ Body Control (J519)" },
    { 0xC155, "Lost Comm w/ Instrument Cluster (J285)" },
    { 0xC164, "Lost Comm w/ HVAC / Climatronic" },
};

const char *dtc_describe(uint16_t code) {
    for (size_t i = 0; i < sizeof(DTC_TABLE) / sizeof(DTC_TABLE[0]); i++) {
        if (DTC_TABLE[i].code == code) {
            return DTC_TABLE[i].desc;
        }
    }
    uint8_t pfx = (uint8_t)((code >> 14) & 0x03);
    uint16_t num = (uint16_t)(code & 0x3FFF);
    if (pfx == 3) return "CAN/Network Communication Fault";
    if (pfx == 1) return "Chassis/ABS Fault";
    if (pfx == 2) return "Body/Comfort Fault";
    if (num < 0x0300) return "Fuel & Air Metering";
    if (num < 0x0400) return "Ignition / Misfire";
    if (num < 0x0500) return "Emissions / EVAP / Cat";
    if (num < 0x0600) return "Speed / Idle / Aux Inputs";
    if (num < 0x0700) return "ECU / Output Circuits";
    if (num < 0x1000) return "Transmission";
    return "VAG Manufacturer-Specific Fault";
}

void dtc_status_flags(uint8_t status, char *out, int cap) {
    if (!out || cap < 2) return;
    out[0] = '\0';
    int n = 0;
    if (status & 0x80) n += snprintf(out + n, cap - n, "%sMIL", n ? "," : "");
    if (status & 0x40) n += snprintf(out + n, cap - n, "%sSTATIC", n ? "," : "");
    if (status & 0x08) n += snprintf(out + n, cap - n, "%sCONF", n ? "," : "");
    if (status & 0x04) n += snprintf(out + n, cap - n, "%sPEND", n ? "," : "");
    if (status & 0x01) n += snprintf(out + n, cap - n, "%sFAIL", n ? "," : "");
    if (n == 0 && status != 0) snprintf(out, cap, "INT");
    else if (n == 0) snprintf(out, cap, "OK");
}
