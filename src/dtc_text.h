// Short descriptions for common generic (SAE) trouble codes. Anything not listed gets a
// generic description from its letter / number range.
#pragma once
#include <Arduino.h>

struct DtcText {
  const char *code;
  const char *text;
};

static const DtcText DTC_TEXT[] = {
  {"P0010", "Intake cam actuator circuit"},
  {"P0011", "Intake cam timing over-advanced"},
  {"P0016", "Crank / cam position mismatch"},
  {"P0030", "O2 heater circuit B1S1"},
  {"P0036", "O2 heater circuit B1S2"},
  {"P0100", "MAF sensor circuit"},
  {"P0101", "MAF sensor range/performance"},
  {"P0102", "MAF sensor circuit low"},
  {"P0103", "MAF sensor circuit high"},
  {"P0106", "MAP sensor range/performance"},
  {"P0107", "MAP sensor circuit low"},
  {"P0108", "MAP sensor circuit high"},
  {"P0112", "Intake air temp sensor low"},
  {"P0113", "Intake air temp sensor high"},
  {"P0115", "Coolant temp sensor circuit"},
  {"P0117", "Coolant temp sensor low"},
  {"P0118", "Coolant temp sensor high"},
  {"P0121", "Throttle position range/perf"},
  {"P0122", "Throttle position sensor low"},
  {"P0123", "Throttle position sensor high"},
  {"P0125", "Coolant too cold for closed loop"},
  {"P0128", "Thermostat: coolant below temp"},
  {"P0130", "O2 sensor circuit B1S1"},
  {"P0131", "O2 sensor low voltage B1S1"},
  {"P0132", "O2 sensor high voltage B1S1"},
  {"P0133", "O2 sensor slow response B1S1"},
  {"P0134", "O2 sensor no activity B1S1"},
  {"P0135", "O2 heater circuit B1S1"},
  {"P0136", "O2 sensor circuit B1S2"},
  {"P0137", "O2 sensor low voltage B1S2"},
  {"P0138", "O2 sensor high voltage B1S2"},
  {"P0140", "O2 sensor no activity B1S2"},
  {"P0141", "O2 heater circuit B1S2"},
  {"P0171", "System too lean (bank 1)"},
  {"P0172", "System too rich (bank 1)"},
  {"P0174", "System too lean (bank 2)"},
  {"P0175", "System too rich (bank 2)"},
  {"P0200", "Injector circuit"},
  {"P0201", "Injector circuit cylinder 1"},
  {"P0202", "Injector circuit cylinder 2"},
  {"P0203", "Injector circuit cylinder 3"},
  {"P0204", "Injector circuit cylinder 4"},
  {"P0205", "Injector circuit cylinder 5"},
  {"P0206", "Injector circuit cylinder 6"},
  {"P0220", "Throttle position B circuit"},
  {"P0300", "Random / multiple misfire"},
  {"P0301", "Cylinder 1 misfire"},
  {"P0302", "Cylinder 2 misfire"},
  {"P0303", "Cylinder 3 misfire"},
  {"P0304", "Cylinder 4 misfire"},
  {"P0305", "Cylinder 5 misfire"},
  {"P0306", "Cylinder 6 misfire"},
  {"P0325", "Knock sensor circuit"},
  {"P0327", "Knock sensor circuit low"},
  {"P0335", "Crankshaft sensor circuit"},
  {"P0336", "Crankshaft sensor range/perf"},
  {"P0340", "Camshaft sensor circuit"},
  {"P0341", "Camshaft sensor range/perf"},
  {"P0400", "EGR flow"},
  {"P0401", "EGR flow insufficient"},
  {"P0410", "Secondary air injection"},
  {"P0420", "Catalyst efficiency low B1"},
  {"P0430", "Catalyst efficiency low B2"},
  {"P0440", "EVAP system"},
  {"P0441", "EVAP incorrect purge flow"},
  {"P0442", "EVAP small leak"},
  {"P0443", "EVAP purge solenoid circuit"},
  {"P0446", "EVAP vent control circuit"},
  {"P0449", "EVAP vent solenoid circuit"},
  {"P0451", "EVAP pressure sensor range"},
  {"P0452", "EVAP pressure sensor low"},
  {"P0453", "EVAP pressure sensor high"},
  {"P0455", "EVAP large leak (gas cap?)"},
  {"P0456", "EVAP very small leak"},
  {"P0457", "EVAP leak: gas cap loose/off"},
  {"P0461", "Fuel level sensor range/perf"},
  {"P0462", "Fuel level sensor low"},
  {"P0463", "Fuel level sensor high"},
  {"P0480", "Cooling fan 1 control circuit"},
  {"P0500", "Vehicle speed sensor"},
  {"P0502", "Vehicle speed sensor low"},
  {"P0505", "Idle control system"},
  {"P0506", "Idle speed lower than expected"},
  {"P0507", "Idle speed higher than expected"},
  {"P0521", "Oil pressure sensor range"},
  {"P0562", "System voltage low"},
  {"P0563", "System voltage high"},
  {"P0601", "ECM memory checksum error"},
  {"P0700", "Transmission fault (see TCM)"},
  {"P0705", "Trans range sensor circuit"},
  {"P0711", "Trans fluid temp sensor range"},
  {"P0715", "Trans input speed sensor"},
  {"P0720", "Trans output speed sensor"},
  {"P0740", "Torque converter clutch circ"},
  {"P0741", "Torque converter clutch perf"},
  {"P0751", "Shift solenoid A performance"},
  {"P0756", "Shift solenoid B performance"},
  {"P2101", "Throttle actuator range/perf"},
  {"P2135", "Throttle sensor 1/2 mismatch"},
  {"P2138", "Pedal sensor D/E mismatch"},
};

static String dtcDescription(const char *code) {
  for (const DtcText &t : DTC_TEXT)
    if (strcmp(t.code, code) == 0) return t.text;
  switch (code[0]) {
    case 'P':
      if (code[1] == '1' || code[1] == '3') return "Manufacturer-specific code";
      return "Powertrain code (look it up)";
    case 'C': return "Chassis / ABS code";
    case 'B': return "Body code";
    case 'U': return "Network / module comms code";
  }
  return "";
}
