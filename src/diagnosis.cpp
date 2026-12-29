// 
// 
// 

#include "diagnosis.h"
#include "utils.h"
#include <strings.h>
#include "perfStats.h"
#include "resetCause.h"
#include "hilProbe.h"
#include "hilFault.h"
#include "oscListeners.h"
#include "serialOsc.h"

String configVersionCompareString[5] = {
	F("CONFIG_VERSION_UNDEFINED"),
	F("CONFIG_VERSION_NOTLOADED"),
	F("CONFIG_VERSION_OLD"),
	F("CONFIG_VERSION_APPLICABLE"),
	F("CONFIG_VERSION_NEW")
};
// =============================================================================
// Diagnosis via USB serial
// =============================================================================

void diagnosisCommand(uint8_t inByte) {
	switch (inByte)
	{
	case 'm':
		printMenu();
		break;
	case 'c':
		printConfigurations();
		break;
	case 's':
		printCurrentState();
		break;
	case 't':
		testMotion();
		break;
#if defined(HAVE_BRAKE) && defined(HIL_PROBE) // test builds only: ignores the brake state
	case 'b':
		testBrake();
		break;
#endif
	case 'G':
		printConfigAsJson();
		break;
	case 'T':
		printStatusAsJson();
		break;
	case '{':
		receiveConfigJson();
		break;
	case 'F':
		receiveFilename();
		break;
	case 'R':
		rebootBoard();
		break;
	case 'p':
		perfStatsPrint();
		break;
#ifdef HIL_PROBE
	case 'P':
		hilProbeSelfTest();
		break;
	case 'Z':
		// HIL test: HardHiZ to every driver, bypassing the brake state machine, to
		// simulate a driver that goes HiZ by itself (overcurrent, thermal, UVLO).
		for (uint8_t i = 0; i < NUM_OF_MOTOR; i++)
			stepper[i].hardHiZ();
		dbgPrint("HIL: hardHiZ sent to all drivers\n");
		break;
	case 'D':
		hilPrintDriversAtBoot();
		break;
	case 'W':
		// HIL test: hang without resetting the watchdog (early warning, then reset).
		dbgPrint("HIL: hanging for the watchdog\n");
		SerialUSB.flush();
		while (true)
			;
		break;
	case 'Y':
		hilDriverStandbyTest();
		break;
	case 'N':
		hilReopenUdp();
		break;
	case 'U':
		hilSendOtherDest();
		break;
	case 'H':
		hilFaultPrint();
		break;
	case 'X':
		hilFaultTrigger();
		break;
#endif
	default:
		break;
	}
}

void printMenu() {
	boldHeader("Diagnosis menu");
	dbgPrint("s: show status\n");
	dbgPrint("c: show config\n");
	dbgPrint("t: test motion\n");
#if defined(HAVE_BRAKE) && defined(HIL_PROBE) // test builds only: ignores the brake state
	dbgPrint("b: test brake\n");
#endif
	dbgPrint("G: print config as JSON\n");
	dbgPrint("T: print status as JSON\n");
	dbgPrint("{: receive config JSON\n");
	dbgPrint("F<filename>: set save filename\n");
	dbgPrint("R: reboot board\n");
	dbgPrint("p: print timing stats [us] and reset them\n");
#ifdef HIL_PROBE
	dbgPrint("P: HIL probe self-test (ch + 1 pulses on each probe with a pin)\n");
	dbgPrint("Z: HIL test, hardHiZ to all drivers (bypasses the brake)\n");
	dbgPrint("D: HIL test, driver CONFIG / STATUS read at boot before the reset\n");
	dbgPrint("Y: HIL test, driver reset line floating for 300 ms (standby), then setup\n");
	dbgPrint("W: HIL test, hang until the watchdog resets the board\n");
	dbgPrint("N: HIL test, reopen the UDP socket (ARP refresh candidate C1)\n");
	dbgPrint("U: HIL test, 1 byte to 255.255.255.255:9 (ARP refresh candidate C2)\n");
	dbgPrint("H: HIL record of the last HardFault / early warning (kept across a reset), then clear it\n");
	dbgPrint("X: HIL test, HardFault (unaligned read)\n");
#endif
}

void testMotion() {
	for (uint8_t i = 0; i < NUM_OF_MOTOR; i++) {
		if (checkMotionStartConditions(i, FWD)) {
			commitMotionStart(i);
			stepper[i].move(FWD, 25600);
		}
	}
}
void printCurrentState() {
	String s;
	bool bt;
	boldHeader("Current Status");
	printHeader("Firmware");
	dbgPrint("Firmware name : %s\n", FIRMWARE_NAME);
	dbgPrint("Firmware version : %d.%d.%d\n",firmwareVersion[0],firmwareVersion[1],firmwareVersion[2]);
	dbgPrint("Compile date : %s, %s\n", COMPILE_DATE, COMPILE_TIME);
	dbgPrint("Applicable config version : %d.%d\n", applicableConfigVersion[0],applicableConfigVersion[1]);
	dbgPrint("Loaded config version : %d.%d [%s]\n", loadedConfigVersion[0], loadedConfigVersion[1],
		configVersionCompareString[checkConfigVersion()].c_str());
	showBoolResult(F("Config and product match"), configProductApplicable);
	uint8_t t;
	printHeader("DIP Switch");
	dbgPrint("BIN : ");
	t = getMyId();
	for (uint8_t i = 0; i < 8; i++) {
		SerialUSB.print(((t >> (7 - i)) & 1) == 1 ? "1" : "0");
		if (i == 3) SerialUSB.print(" ");
	}
	dbgPrint("\nDEC : %d\n", t);
	printHeader("Ethernet");
	t = Ethernet.hardwareStatus();
	dbgPrint("Ethernet hardware status: %d ", t);
	switch (t)
	{
	case EthernetNoHardware:
		s = F("-EthernetNoHardware");
		break;
	case EthernetW5100:
		s = F("-EthernetW5100");
		break;
	case EthernetW5200:
		s = F("-EthernetW5200");
		break;
	case EthernetW5500:
		s = F("-EthernetW5500");
		break;
	default:
		break;
	}
	SerialUSB.println(s);
	t = Ethernet.linkStatus();
	dbgPrint("Ethernet link status: %d ", t);
	switch (t)
	{
	case Unknown:
		s = F("-Unknown");
		break;
	case LinkON:
		s = F("-LinkON");
		break;
	case LinkOFF:
		s = F("-LinkOff");
		break;
	default:
		break;
	}
	SerialUSB.println(s);
	showBoolResult(F("isDestIpSet"), isDestIpSet);
	printIpAddress(F("Destination Ip"), destIp);
	printIpAddress(F("Current My Ip"), myIp);
	dbgPrint("Current MAC address : %02X:%02X:%02X:%02X:%02X:%02X\n",mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
	{
		// The MAC address the last send went to (readDestMac(): FF:...:FF after a broadcast).
		uint8_t dm[6];
		readDestMac(dm);
		dbgPrint("Destination MAC address : %02X:%02X:%02X:%02X:%02X:%02X\n", dm[0], dm[1], dm[2], dm[3], dm[4], dm[5]);
	}
	dbgPrint("Current outPort : %d\n", outPort);

#ifdef HAVE_SD
	printHeader("microSD");
	showBoolResult(F("SD library initialize succeeded"), sdInitializeSucceeded);
	showBoolResult(F("SD config file open succeeded"), configFileOpenSucceeded);
	showBoolResult(F("SD config JSON parse succeeded"), configFileParseSucceeded);
	if (bootConfigWarnings.total > 0) {
		dbgPrint("Config values clamped or ignored: %d\n", bootConfigWarnings.total);
		char text[96];
		for (uint8_t i = 0; i < bootConfigWarnings.total && i < CONFIG_WARNING_MAX; i++) {
			configWarningText(bootConfigWarnings, i, text, sizeof(text));
			dbgPrint("  %s\n", text);
			Watchdog.reset();
		}
	}
#endif
	printHeader("Motor Driver");
	uint16_t status[NUM_OF_MOTOR];
	uint32_t temp = 0;
	for (uint8_t i = 0; i < NUM_OF_MOTOR; i++) {
		status[i] = stepper[i].getParam(REG_STATUS); // GetStatus would clear the latched flags
		temp += status[i];
	}
	showBoolResult(F("Motor driver SPI connection established"), temp != 0);
	if (temp != 0) {
		for (uint8_t i = 0; i < NUM_OF_MOTOR; i++)
		{
			temp = 0;
			dbgPrint("Driver ID#%d\n", i + MOTOR_ID_FIRST);
			temp = stepper[i].getPos();
			dbgPrint("\tABS_POS: 0x%02X (%dstep)\n",temp, temp);
			temp = stepper[i].getElPos();
			dbgPrint("\tEL_POS: 0x%02X (Fullstep:%d, Microstep:%d)\n", temp, (temp>>7),(temp&0x7F));
			temp = stepper[i].getMark();
			dbgPrint("\tMARK: 0x%02X (%dstep)\n", temp, temp);
			dbgPrint("\tSPEED: 0x%02X (%.1fstep/s)\n", stepper[i].getParam(SPEED), stepper[i].getSpeed());
			dbgPrint("\tACC: 0x%02X (%.1fstep/s/s)\n", stepper[i].getAccRaw(), stepper[i].getAcc());
			dbgPrint("\tDEC: 0x%02X (%.1fstep/s/s)\n", stepper[i].getDecRaw(), stepper[i].getDec());
			dbgPrint("\tMAX_SPEED: 0x%02X (%.1fstep/s)\n", stepper[i].getMaxSpeedRaw(), stepper[i].getMaxSpeed());
			dbgPrint("\tMIN_SPEED: 0x%02X (%.1fstep/s)\n", stepper[i].getMinSpeedRaw(), stepper[i].getMinSpeed());
			dbgPrint("\tFS_SPD: 0x%02X (%.1fstep/s)\n", stepper[i].getFullSpeedRaw(), stepper[i].getFullSpeed());
			temp = stepper[i].getHoldKVAL();
			dbgPrint("\tKVAL_HOLD: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getRunKVAL();
			dbgPrint("\tKVAL_RUN: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getAccKVAL();
			dbgPrint("\tKVAL_ACC: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getDecKVAL();
			dbgPrint("\tKVAL_DEC: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getParam(INT_SPD);
			dbgPrint("\tINT_SPD: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getParam(ST_SLP);
			dbgPrint("\tST_SLP: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getParam(FN_SLP_ACC);
			dbgPrint("\tFN_SLP_ACC: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getParam(FN_SLP_DEC);
			dbgPrint("\tFN_SLP_DEC: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getParam(K_THERM);
			dbgPrint("\tK_THERM: 0x%02X (%.1f)\n", temp, (1.0f+(float)temp*0.03125f));
			temp = stepper[i].getParam(ADC_OUT);
			dbgPrint("\tADC_OUT: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getOCThreshold();
#ifdef DRIVER_POWERSTEP01
			dbgPrint("\tOCD_TH: 0x%02X (%.1fmA)\n", temp, (float)(temp+1)*312.5f);
#elif defined(DRIVER_L6470)
			dbgPrint("\tOCD_TH: 0x%02X (%.1fmA)\n", temp, (float)(temp+1)*375.0f);
#endif
			temp = stepper[i].getParam(STALL_TH);
#ifdef DRIVER_POWERSTEP01
			dbgPrint("\tSTALL_TH: 0x%02X (%.1fmA)\n", temp, (float)(temp+1)*312.5f);
#elif defined(DRIVER_L6470)
			dbgPrint("\tSTALL_TH: 0x%02X (%.1fmA)\n", temp, (float)(temp+1)*31.25f);
#endif
			temp = stepper[i].getStepMode();
			dbgPrint("\tSTEP_MODE: 0x%02X (%d)\n", temp, temp);
			temp = stepper[i].getParam(ALARM_EN);
			dbgPrint("\tALARM_EN: 0x%02X (", temp);
			for (uint8_t i = 0; i < 8; i++) {
				SerialUSB.print(((temp >> (7 - i)) & 1) == 1 ? "1" : "0");
				if (i == 3) SerialUSB.print(" ");
			}
			SerialUSB.println(")");

			temp = stepper[i].getParam(CONFIG);
			dbgPrint("\tCONFIG: 0x%02X\n", temp);
			dbgPrint("\t  OSC_SEL: %d\n", temp&0x7);
			dbgPrint("\t  EXT_CLK: %d\n", (temp>>3)&0x1);
			dbgPrint("\t  SW_MODE: %d\n", (temp>>4)&0x1);
#ifdef DRIVER_POWERSTEP01
			if (isCurrentMode[i])
				dbgPrint("\t  EN_TQREG: %d\n", (temp>>5)&0x1);
			else
				dbgPrint("\t  EN_VSCOMP: %d\n", (temp>>5)&0x1);

			dbgPrint("\t  OC_SD: %d\n", (temp>>7)&0x1);
			dbgPrint("\t  UVLOVAL: %d\n", (temp>>8)&0x1);
			dbgPrint("\t  VCCVAL: %d\n", (temp>>9)&0x1);
			if (isCurrentMode[i])
			{
				dbgPrint("\t  TSW: %d\n", (temp>>10)&0x1F);
				dbgPrint("\t  PRED_EN: %d\n", (temp>>15)&0x1);
			}
			else{
				dbgPrint("\t  F_PWM_DEC: %d\n", (temp>>10)&0x7);
				dbgPrint("\t  F_PWM_INT: %d\n", (temp>>13)&0x7);
			}
			
#elif defined(DRIVER_L6470)
			dbgPrint("\t  EN_VSCOMP: %d\n", (temp>>5)&0x1);
			dbgPrint("\t  OC_SD: %d\n", (temp>>7)&0x1);
			dbgPrint("\t  POW_SR: %d\n", (temp>>8)&0x3);
			dbgPrint("\t  F_PWM_DEC: %d\n", (temp>>10)&0x7);
			dbgPrint("\t  F_PWM_INT: %d\n", (temp>>13)&0x7);
#endif

			dbgPrint("\tSTATUS: 0x%02X\n", status[i]);
			bt = (status[i] & STATUS_HIZ) > 0; // HiZ, high for HiZ
			showBoolResult(F("\t  High impedance state"), bt);
			showBoolResult(F("\t  BUSY"), !(status[i] & STATUS_BUSY));
			bt = (status[i] & STATUS_DIR) > 0;
			s = (bt ? "Forward" : "Reverse");
			dbgPrint("\t  Motor direction : %s\n", s.c_str());
			t = (status[i] & STATUS_MOT_STATUS) >> 5;
			switch (t)
			{
			case 0:
				s = "Stopped";
				break;
			case 1:
				s = "Acceleration";
				break;
			case 2:
				s = "Deceleration";
				break;
			case 3:
				s = "Constant speed";
				break;
			default:
				break;
			}
			dbgPrint("\t  Motor status : %s\n", s.c_str());

			t = (status[i] & STATUS_UVLO) == 0;
			showBoolResult("\t  UVLO (Undervoltage lock out)", t);
#ifdef DRIVER_POWERSTEP01
			// UVLO_ADC, active low, latched: ADCIN below the ADC UVLO threshold. On the
			// STEP400 the limit switch pulls ADCIN to GND, so a pressed limit switch shows Yes.
			t = (status[i] & STATUS_UVLO_ADC) == 0;
			showBoolResult("\t  UVLO_ADC (ADCIN undervoltage)", t);
#endif

#ifdef DRIVER_L6470
        	t = (status[i] & (STATUS_TH_WRN|STATUS_TH_SD)) >> 10;
       	 	t = (~t)&0x0003U;
#elif defined(DRIVER_POWERSTEP01)
        	t = (status[i] & STATUS_TH_STATUS) >> 11;
#endif
			switch (t)
			{
			case 0:
				s = "Normal";
				break;
			case 1:
				s = "Warning";
				break;
#ifdef DRIVER_L6470
			// bit 0: TH_WRN, bit 1: TH_SD (both active low in STATUS, inverted above)
			case 2:
				s = "Shutdown";
				break;
			case 3:
				s = "Warning and shutdown";
				break;
#elif defined(DRIVER_POWERSTEP01)
			case 2:
				s = "Bridge shutdown";
				break;
			case 3:
				s = "Device shutdown";
				break;
#endif
			default:
				break;
			}
			dbgPrint("\t  Thermal status : %s\n", s.c_str());

			t = (status[i] & STATUS_OCD) == 0;
			showBoolResult("\t  OCD (Overcurrent detection)", t);

#ifdef DRIVER_L6470
        	t = (status[i] & (STATUS_STEP_LOSS_A | STATUS_STEP_LOSS_B)) >> 13;
#elif defined(DRIVER_POWERSTEP01)
        	t = (status[i] & (STATUS_STALL_A | STATUS_STALL_B)) >> 14;
#endif
			bt = (t != 3);
			showBoolResult("\t  Stalled", bt);

			// SW_F, low for open, high for close
			bool swF = (status[i] & STATUS_SW_F);
			dbgPrint("\t  SW_F: %d ", swF);
			if (swF == 1) {
				dbgPrint("-HOME sensor input closed.\n");
			}
			else {
				dbgPrint("-HOME sensor input open.\n");
			}
			Watchdog.reset();
		}
	}
	
	printHeader("Modes");
	printAllBools(F("Servo Mode"),isServoMode);
#ifdef DRIVER_POWERSTEP01
	printAllBools(F("Current Mode"), isCurrentMode);
#endif
#ifdef HAVE_BRAKE
	printAllBools(F("Electromagnetic Brake Enable"),electromagnetBrakeEnable);
	dbgPrint("Brake status :\n");
	const char *const bsText[BRAKE_STATE_COUNT] = {"ENGAGED","RELEASING","RELEASED","STOPPING","ENGAGING","FREE"};
	for (uint8_t i=0; i<NUM_OF_MOTOR; i++) {
		dbgPrint("#%d : %d %s\n",i + MOTOR_ID_FIRST,brakeStatus[i],bsText[brakeStatus[i]]);
	}
#endif
	printAllData(F("Homing status"), homingStatus);
}

void printConfigurations() {
	boldHeader("Configurations");
	printHeader("Config file");
	//showBoolResult(F("SD library initialize succeeded"), sdInitializeSucceeded);
	showBoolResult(F("SD config file open succeeded"), configFileOpenSucceeded);
	showBoolResult(F("SD config file parse succeeded"), configFileParseSucceeded);
	dbgPrint("configTargetProduct : %s\n", configTargetProduct.c_str());
	showBoolResult(F("Config and product match"), configProductApplicable);
	dbgPrint("configName : %s\n", configName.c_str());
	dbgPrint("config version : %d.%d [%s]\n", loadedConfigVersion[0], loadedConfigVersion[1],
		configVersionCompareString[checkConfigVersion()].c_str());

	printHeader("Network");
	printIpAddress(F("My Ip from Config"), IPAddress(cfg.myIp[0], cfg.myIp[1], cfg.myIp[2], cfg.myIp[3]));
	showBoolResult(F("isMyIpAddId"), isMyIpAddId);
	printIpAddress(F("Dest Ip"), destIp);
	printIpAddress(F("DNS"), dns);
	printIpAddress(F("Gateway"), gateway);
	printIpAddress(F("Subnet mask"), subnet);
	dbgPrint("MAC address from Config: %02X:%02X:%02X:%02X:%02X:%02X\n",
		cfg.mac[0], 
		cfg.mac[1], 
		cfg.mac[2], 
		cfg.mac[3], 
		cfg.mac[4], 
		cfg.mac[5]);
	showBoolResult(F("isMacAddId"), isMacAddId);
	dbgPrint("inPort : %d\n", inPort);
	dbgPrint("outPort from Config : %d\n", cfg.outPort);
	showBoolResult(F("isOutPortAddId"), isOutPortAddId);
	showBoolResult(F("bootedMsgEnable"), bootedMsgEnable);
	showBoolResult(F("isDestIpSet"), isDestIpSet);
	showBoolResult(F("reportErrors"), reportErrors);

	printHeader(F("Report & Alarm"));
	printAllBools(F("reportBUSY"), reportBUSY);
	printAllBools(F("reportHiZ"), reportHiZ);
	printAllBools(F("reportHomeSwStatus"), reportHomeSwStatus);
	printAllBools(F("reportDir"), reportDir);
	printAllBools(F("reportMotorStatus"), reportMotorStatus);
	printAllBools(F("reportSwEvn"), reportSwEvn);
	printAllBools(F("reportUVLO"), reportUVLO);
	printAllBools(F("reportThermalStatus"), reportThermalStatus);
	printAllBools(F("reportOCD"), reportOCD);
	printAllBools(F("reportStall"), reportStall);
#if defined(HAVE_LIMIT_ADC) || defined(HAVE_LIMIT_GPIO)
	printAllBools(F("reportLimitSwStatus"), reportLimitSwStatus);
#endif
	printAllData(F("reportPosition Interval"), reportPositionInterval);
	dbgPrint("reportPositionList Interval : %d\n", reportPositionListInterval);
	printAllData("OCThreshold", overCurrentThreshold);

	printHeader("driverSettings");
	printAllBools(F("homingAtStartup"), bHomingAtStartup);
	printAllData(F("homingDirection(1:FWD,0:REV)"), homingDirection);
	// dbgPrint("homingDirection(1:FWD,0:REV) : %d, %d, %d, %d, %d, %d, %d, %d\n", homingDirection[0], homingDirection[1], homingDirection[2], homingDirection[3], homingDirection[4], homingDirection[5], homingDirection[6], homingDirection[7]);
	printAllData(F("homingSpeed"), homingSpeed);
	printAllData(F("homeSwMode"), homeSwMode);
	printAllBools(F("prohibitMotionOnHomeSw"),bProhibitMotionOnHomeSw);
#if defined(HAVE_LIMIT_ADC) || defined(HAVE_LIMIT_GPIO)
	printAllData(F("limitSwMode"), limitSwMode);
	printAllBools(F("prohibitMotionOnLimitSw"),bProhibitMotionOnLimitSw);
#endif
	printAllData(F("goUntilTimeout"), goUntilTimeout);
	printAllData(F("releaseSwTimeout"), releaseSwTimeout);
	printAllData(F("microStepMode"), microStepMode);
	printAllData(F("slewRate"), slewRateNum);
#ifdef HAVE_BRAKE
	printAllBools(F("electromagnetBrakeEnable"), electromagnetBrakeEnable);
	printAllData(F("brakeTransitionDuration"), brakeTransitionDuration);
#endif
	printHeader(F("speedProfile"));
	printAllData(F("acc"), acc);
	printAllData(F("dec"), dec);
	printAllData(F("maxSpeed"), maxSpeed);
	printAllData(F("fullStepSpeed"), fullStepSpeed);
	printAllData("minSpeed", minSpeed);

	printHeader(F("Voltage mode"));
	printAllData(F("kvalHold"), kvalHold);
	printAllData(F("kvalRun"), kvalRun);
	printAllData(F("kvalAcc"), kvalAcc);
	printAllData(F("kvalDec"), kvalDec);
	printAllData(F("intersectSpeed"), intersectSpeed);
	printAllData(F("startSlope"), startSlope);
	printAllData(F("accFinalSlope"), accFinalSlope);
	printAllData(F("decFinalSlope"), decFinalSlope);
	printAllData(F("stallThreshold"), stallThreshold);
	printAllBools("lowSpeedOptimizeEnable", lowSpeedOptimizeEnable);
	printAllData("lowSpeedOptimizeThreshold", lowSpeedOptimizeThreshold);
#ifdef DRIVER_POWERSTEP01
	printHeader("Current mode");
	printAllData("tvalHold", tvalHold);
	printAllData("tvalRun", tvalRun);
	printAllData("tvalAcc", tvalAcc);
	printAllData("tvalDec", tvalDec);
	printAllData("fastDecaySetting", fastDecaySetting);
	printAllData("minOnTime", minOnTime);
	printAllData("minOffTime", minOffTime);
#endif
	printHeader(F("Servo mode"));
	printAllData(F("kP"), kP);
	printAllData(F("kI"), kI);
	printAllData(F("kD"), kD);
}

void printTitle(String title) {
	dbgPrint("%s : ", title.c_str());
}
void showBoolResult(String title, bool val) {
	String res = (val) ? "Yes" : "No";
	printTitle(title);
	SerialUSB.println(res);
}

template <class T>
void printAllData(String title, T* val) {
	String out;
	printTitle(title);
	for (uint8_t i = 0; i < NUM_OF_MOTOR; i++)
	{
		out += val[i];
		if (i < (NUM_OF_MOTOR-1)) out +=", ";
	}
	SerialUSB.println(out);
}

void printAllBools(String title, bool* val) {
	String out;
	printTitle(title);
	SerialUSB.print(" ");
	for (uint8_t i = 0; i < NUM_OF_MOTOR; i++)
	{
		out += (val[i]) ? "Yes" : "No";
		if (i<(NUM_OF_MOTOR-1)) out +=", ";
	}
	
	SerialUSB.println(out);
}

void printIpAddress(String title, IPAddress ip) {
	dbgPrint("%s : %d.%d.%d.%d\n", title.c_str(), ip[0], ip[1], ip[2], ip[3]);
}

void boldHeader(String header) {
	dbgPrint("============== %s ==============\n", header.c_str());
}
void printHeader(String header) {
	dbgPrint("-------------- %s --------------\n", header.c_str());
}
#if defined(HAVE_BRAKE) && defined(HIL_PROBE) // test builds only: ignores the brake state
void testBrake(){
	static uint8_t brakeTestCount =0;
	setBrake(brakeTestCount, LOW);
	dbgPrint("Turn off #%d, ", brakeTestCount + 1);
	brakeTestCount++;
	if(brakeTestCount >= NUM_OF_MOTOR) {
		brakeTestCount = 0;
	}
	dbgPrint("Turn on #%d\n", brakeTestCount+ 1);
	setBrake(brakeTestCount, HIGH);
}
#endif

// =============================================================================
// Web Serial API commands / JSON config serialization / SD save
// =============================================================================

// Serialize all config sections (excluding "board") to any Print stream.
// Each section uses a scoped JsonDocument freed before the next begins.
// Caller is responsible for outer braces and any preceding content.
// The saved settings (cfg); '{' passes the settings it is about to save.
void serializeConfigSectionsTo(Print& out) {
	serializeConfigSectionsTo(out, cfg, cfgConfigName);
}

void serializeConfigSectionsTo(Print& out, const ConfigSettings& c, const String& name) {
	// Information (first section - no leading comma)
	{
		JsonDocument doc;
		JsonObject obj = doc.to<JsonObject>();
		obj["configName"] = name;
		JsonArray cfgVer = obj["configVersion"].to<JsonArray>();
		// Without a configuration loaded at start, the version and product of this
		// firmware: the next boot applies the saved file.
		cfgVer.add(configFileParseSucceeded ? loadedConfigVersion[0] : (int8_t)applicableConfigVersion[0]);
		cfgVer.add(configFileParseSucceeded ? loadedConfigVersion[1] : (int8_t)applicableConfigVersion[1]);
		if (configFileParseSucceeded)
			obj["targetProduct"] = configTargetProduct;
		else
			obj["targetProduct"] = PRODUCT_NAME;
		out.print(F("\"information\":"));
		serializeJson(doc, out);
	}
	Watchdog.reset();

	// The saved settings, not the running values
	for (uint8_t section = 0; section < CONFIG_SECTION_COUNT; section++) {
		if (!configSectionUsed(section, configBoard)) continue;
		JsonDocument doc;
		configWriteSection(c, section, doc.to<JsonObject>(), configBoard);
		out.print(F(",\""));
		out.print(configSectionNames[section]);
		out.print(F("\":"));
		serializeJson(doc, out);
		Watchdog.reset();
	}
}

void printConfigAsJson() {
	SerialUSB.print(F("{"));

	// Board metadata (runtime-only, not saved to SD)
	{
		JsonDocument doc;
		JsonObject obj = doc.to<JsonObject>();
		obj["product"] = PRODUCT_NAME;
		obj["numMotors"] = NUM_OF_MOTOR;
		JsonArray fwVer = obj["firmwareVersion"].to<JsonArray>();
		for (uint8_t i = 0; i < 3; i++) fwVer.add(firmwareVersion[i]);
		obj["configFilename"] = configFilename;
		obj["oscSerial"] = SERIAL_OSC_VERSION;
		SerialUSB.print(F("\"board\":"));
		serializeJson(doc, SerialUSB);
	}
	Watchdog.reset();

	SerialUSB.print(F(","));
	serializeConfigSectionsTo(SerialUSB);
	SerialUSB.println(F("}"));
}

void printStatusAsJson() {
	SerialUSB.print(F("{\"board\":"));
	{
		JsonDocument doc;
		JsonObject board = doc.to<JsonObject>();
		board["product"] = PRODUCT_NAME;
		board["mcu"] = mcuName();
		board["resetCause"] = resetCause;
		board["resetCauseRaw"] = resetCauseRaw;
		JsonArray fwVer = board["firmwareVersion"].to<JsonArray>();
		for (uint8_t i = 0; i < 3; i++) fwVer.add(firmwareVersion[i]);
		board["oscSerial"] = SERIAL_OSC_VERSION;
		JsonArray boardMyIp = board["myIp"].to<JsonArray>();
		for (uint8_t i = 0; i < 4; i++) boardMyIp.add(myIp[i]);
		board["myId"] = getMyId();
		board["linkStatus"] = Ethernet.linkStatus();
		// MAC address the last send went to (readDestMac(): 255 x 6 after a broadcast,
		// 0 x 6 if the socket is not open).
		uint8_t dm[6];
		readDestMac(dm);
		JsonArray destMac = board["destMac"].to<JsonArray>();
		for (uint8_t i = 0; i < 6; i++) destMac.add(dm[i]);
		board["arpPending"] = isArpResolvePending(); // resolving the MAC address of destIp (arpResolve.h)
#ifdef HAVE_SD
		board["sdInitialized"] = sdInitializeSucceeded;
		board["configLoaded"] = configFileParseSucceeded;
		board["configFilename"] = configFilename;
#else
		board["sdInitialized"] = false;
		board["configLoaded"] = false;
		board["configFilename"] = configFilename;
#endif
		serializeJson(doc, SerialUSB);
	}

	SerialUSB.print(F(",\"motors\":["));
	for (uint8_t i = 0; i < NUM_OF_MOTOR; i++) {
		if (i > 0) SerialUSB.print(F(","));
		{
			JsonDocument doc;
			JsonObject obj = doc.to<JsonObject>();
			obj["position"] = stepper[i].getPos();
			obj["speed"] = stepper[i].getSpeed();
			obj["busy"] = busy[i];
			obj["HiZ"] = HiZ[i];
			obj["dir"] = dir[i];
			obj["motorStatus"] = motorStatus[i];
			obj["homeSwState"] = homeSwState[i];
			obj["uvlo"] = uvloStatus[i];
			obj["thermalStatus"] = thermalStatus[i];
			// The flags of the last status read (latched in the driver since the read before)
			obj["ocd"] = overCurrentReport[i].flagNow;
			obj["stall"] = stallReport[i].flagNow;
#if defined(HAVE_LIMIT_ADC) || defined(HAVE_LIMIT_GPIO)
			obj["limitSwState"] = limitSwState[i];
#endif
			obj["homingStatus"] = homingStatus[i];
			obj["isServoMode"] = isServoMode[i];
			serializeJson(doc, SerialUSB);
		}
		Watchdog.reset();
	}
	SerialUSB.println(F("]}"));
}


void receiveConfigJson() {
	const size_t BUF_SIZE = 4096;
	char* jsonBuf = (char*)malloc(BUF_SIZE);
	if (!jsonBuf) {
		SerialUSB.println(F("{\"result\":\"error\",\"message\":\"Out of memory\"}"));
		return;
	}

	uint16_t pos = 0;
	int depth = 1;
	bool inString = false, escaped = false; // braces in a string do not count
	uint32_t startTime = millis();

	// The opening '{' was already consumed as the command byte
	jsonBuf[pos++] = '{';

	uint32_t lastWdtReset = millis();
	while (depth > 0) {
		// Throttle Watchdog.reset(): WDT SYNCBUSY takes ~2-3 ms at 1024 Hz,
		// calling it every iteration starves the USB endpoint re-arm ISR.
		uint32_t now = millis();
		if (now - lastWdtReset >= 50) {
			Watchdog.reset();
			lastWdtReset = now;
		}
		checkSerialLink(); // loop() does not run
		if ((now - startTime) > 10000UL) {
			while (SerialUSB.available()) SerialUSB.read(); // drain so stale bytes don't fire commands
			free(jsonBuf);
			SerialUSB.println(F("{\"result\":\"error\",\"message\":\"Timeout\"}"));
			return;
		}
		if (!SerialUSB.available()) continue;
		char c = (char)SerialUSB.read();
		if (pos >= BUF_SIZE - 1) {
			while (SerialUSB.available()) SerialUSB.read(); // drain
			free(jsonBuf);
			SerialUSB.println(F("{\"result\":\"error\",\"message\":\"Buffer overflow\"}"));
			return;
		}
		jsonBuf[pos++] = c;
		if (escaped) escaped = false;
		else if (inString) {
			if (c == '\\') escaped = true;
			else if (c == '"') inString = false;
		}
		else if (c == '"') inString = true;
		else if (c == '{') depth++;
		else if (c == '}') depth--;
	}
	jsonBuf[pos] = '\0';
	Watchdog.reset();

	// ---------------------------------------------------------------
	// The received values go into a copy of the saved settings (cfg), section by section
	// with a filtered deserialization (low peak heap usage). Nothing running changes; the
	// board applies the saved file after a reboot. If a section cannot be parsed, or the
	// save fails, cfg stays as it was.
	// ---------------------------------------------------------------
	ConfigSettings next = cfg;
	String nextName = cfgConfigName;
	ConfigWarnings warnings = {};

	// Information: configName only; version and targetProduct are read-only
	{
		JsonDocument filter;
		filter["information"]["configName"] = true;
		JsonDocument doc;
		if (deserializeJson(doc, jsonBuf, DeserializationOption::Filter(filter))) { goto parse_error; }
		JsonVariant name = doc["information"]["configName"];
		if (name.is<const char*>()) nextName = name.as<const char*>();
		else if (!name.isNull()) configAddWarning(warnings, 0, -1, CONFIG_WARN_NAME);
	}
	Watchdog.reset();

	for (uint8_t section = 0; section < CONFIG_SECTION_COUNT; section++) {
		JsonDocument filter;
		filter[configSectionNames[section]] = true;
		JsonDocument doc;
		if (deserializeJson(doc, jsonBuf, DeserializationOption::Filter(filter))) { goto parse_error; }
		configReadSection(next, section, doc[configSectionNames[section]], configBoard, warnings);
		Watchdog.reset();
	}
	configNormalize(next);

	// Free the receive buffer BEFORE SD write to reclaim 4 KB of heap.
	free(jsonBuf);
	// next is written to the card; cfg takes it only when the save succeeded (no second
	// copy on the stack to restore cfg).
	if (saveCurrentConfigAsJson(next, nextName, warnings)) {
		cfg = next;
		cfgConfigName = nextName;
	}
	return;

parse_error:
	free(jsonBuf);
	SerialUSB.println(F("{\"result\":\"error\",\"message\":\"JSON parse failed\"}"));
	// No drain needed here — jsonBuf was fully consumed before parsing.
}


void receiveFilename() {
	char buf[MAX_CONFIG_FILENAME + 1]; // one more, to tell a name that is too long
	uint8_t idx = 0;
	uint32_t t = millis();
	// Typed by hand, the characters can be more than the watchdog early warning apart:
	// reset it every 50 ms, as receiveConfigJson() does (SYNCBUSY takes 2-3 ms). The
	// whole name is limited to 10 s, the timeout of '{', so a stream without a line end
	// does not hold the loop with the watchdog reset.
	const uint32_t startTime = t;
	uint32_t lastWdtReset = t;
	while (((millis() - t) < 2000) && ((millis() - startTime) < 10000UL)) {
		const uint32_t now = millis();
		if (now - lastWdtReset >= 50) {
			Watchdog.reset();
			lastWdtReset = now;
		}
		checkSerialLink(); // loop() does not run
		if (SerialUSB.available()) {
			char c = SerialUSB.read();
			if (c == '\n' || c == '\r') break;
			if (idx < MAX_CONFIG_FILENAME) buf[idx++] = c;
			t = millis();
		}
	}
	buf[idx] = '\0';

	if (!configFilenameAllowed(buf)) {
		SerialUSB.println(F("{\"result\":\"error\",\"message\":\"Filename must be /config.txt or /*.json (not starting with '.'), at most 63 bytes\"}"));
		return;
	}

	strncpy(configFilename, buf, MAX_CONFIG_FILENAME);
	SerialUSB.print(F("{\"result\":\"ok\",\"configFilename\":\""));
	SerialUSB.print(configFilename);
	SerialUSB.println(F("\"}"));
}

// Shared SD save body. Both saveCurrentConfigAsJson() and saveCurrentConfigToSd()
// call this with the appropriate response callback.
//
// Does NOT call SD.begin(): SD.begin() sends CMD0 which resets the card internally.
// The first writeBlock() after a CMD0 reset takes ~100-600 ms on some SD cards
// (NAND block erase / internal GC), firing the watchdog before the operation
// returns. The SD state from loadConfig() at boot is already valid — no re-init needed.
//
// Watchdog is DISABLED for the entire SD sequence and re-enabled when done.
// The SD library itself has a 600 ms waitNotBusy() timeout for every SPI transaction,
// so each operation terminates on its own — the watchdog provides no additional safety
// here. Re-enabling after file.close() restores normal protection.
//
// The configuration is written to a temporary file in the same directory, closed, and only
// then replaces the saved file (sd.remove() of the old file, sd.rename() of the new one),
// so a save that fails while it writes (card full, directory full, a path that cannot be
// created, a write error) leaves the saved file as it was. The file is created at
// position 0 with fileSize_=0, so its directory entry has the exact byte count of the new
// JSON: no old-file tail bytes, and a PC reads a clean compact JSON file.
//
// The name of the temporary file starts with '.', so loadConfig() never takes a file left
// by a power cut for a configuration (findFirstValidJson() skips such names).
// A power cut between sd.remove() and sd.rename() leaves no file with the saved name, only
// the temporary one; there is no recovery at start-up.
static void sdTempName(char* tmp, size_t size) {
	const char* slash = strrchr(configFilename, '/'); // configFilename starts with '/'
	const size_t dirLen = slash ? (size_t)(slash - configFilename) + 1 : 0;
	const char* base = configFilename + dirLen;
	const char* suffix = ".tmp";
	const size_t baseLen = strlen(base);
	size_t n = dirLen;
	memcpy(tmp, configFilename, dirLen);
	tmp[n++] = '.';
	if (n + baseLen + strlen(suffix) < size) {
		memcpy(tmp + n, base, baseLen);
		n += baseLen;
		memcpy(tmp + n, suffix, strlen(suffix) + 1);
	} else {
		// A name too long for the buffer: a fixed one (the directory is the same).
		strcpy(tmp + n, "sdcfg.tmp");
	}
}

static bool sdSaveConfig(const ConfigSettings& c, const String& name) {
#ifdef HAVE_SD
	if (!sdInitializeSucceeded) {
		return false;
	}
	char tmp[MAX_CONFIG_FILENAME + 16];
	sdTempName(tmp, sizeof(tmp));
	// The first write to the card can take long (the save measured 82-86 ms by /saveConfig
	// on the HIL bench, but the card's own delays are not bounded); the watchdog (early
	// warning about 250 ms, WATCHDOG_TIMEOUT_MS) is off until the file is closed, then
	// enabled again.
	Watchdog.disable();
	bool ok = false;
	bool renameFailed = false;
	sd.remove(tmp); // a temporary file left by an earlier save
	File32 file;
	file.open(tmp, O_RDWR | O_CREAT);
	if (file.isOpen()) {
		file.print(F("{"));
		serializeConfigSectionsTo(file, c, name);
		file.println(F("}"));
		ok = !file.getWriteError();
		ok = file.close() && ok;
	}
	if (ok) {
		sd.remove(configFilename);
		ok = sd.rename(tmp, configFilename);
		renameFailed = !ok; // the saved file is gone: keep the temporary one
	}
	if (!ok && !renameFailed) {
		sd.remove(tmp);
	}
	Watchdog.enable(WATCHDOG_TIMEOUT_MS);
	restartSerialLinkTimeout();
	return ok;
#else
	return false;
#endif
}

static void printWarningList(const ConfigWarnings& warnings) {
	const uint8_t n = warnings.total < CONFIG_WARNING_MAX ? warnings.total : CONFIG_WARNING_MAX;
	char text[96];
	for (uint8_t i = 0; i < n; i++) {
		configWarningText(warnings, i, text, sizeof(text));
		if (i > 0) SerialUSB.print(',');
		SerialUSB.print('"');
		SerialUSB.print(text);
		SerialUSB.print('"');
		Watchdog.reset();
	}
	if (warnings.total > n) {
		SerialUSB.print(F(",\"and "));
		SerialUSB.print(warnings.total - n);
		SerialUSB.print(F(" more\""));
	}
}

bool saveCurrentConfigAsJson(const ConfigSettings& c, const String& name, const ConfigWarnings& warnings) {
	if (sdSaveConfig(c, name)) {
		SerialUSB.print(F("{\"result\":\"ok\",\"message\":\"Saved to SD. Reboot (send 'R') to apply.\""));
		if (warnings.total > 0) {
			SerialUSB.print(F(",\"warnings\":["));
			printWarningList(warnings);
			SerialUSB.print(']');
		}
		SerialUSB.println('}');
		return true;
	} else {
#ifdef HAVE_SD
		SerialUSB.println(sdInitializeSucceeded
			? F("{\"result\":\"error\",\"message\":\"SD open failed\"}")
			: F("{\"result\":\"error\",\"message\":\"No SD card\"}"));
#else
		SerialUSB.println(F("{\"result\":\"error\",\"message\":\"No SD support on this board\"}"));
#endif
		return false;
	}
}

void saveCurrentConfigToSd() {
	if (sdSaveConfig(cfg, cfgConfigName)) {
		sendOneDatum("/saveConfig", "Saved to SD. Reboot to apply.");
	} else {
#ifdef HAVE_SD
		sendOneDatum("/error/saveConfig",
			sdInitializeSucceeded ? "SD open failed" : "No SD card");
#else
		sendOneDatum("/error/saveConfig", "No SD support on this board");
#endif
	}
}

// SerialUSB.flush() only waits until the reply is handed to the USB controller, not until
// the host has read it. The reset disconnects USB, and a reply still pending is lost (seen
// without a brake wait). The config tool waits 3 s for the reply.
static constexpr uint16_t REBOOT_REPLY_MIN_WAIT_MS = 50;

void rebootBoard() {
	// Reply first: the brakes can take up to 1 s, and the config tool waits 3 s for it.
	SerialUSB.println(F("{\"result\":\"ok\",\"message\":\"Rebooting...\"}"));
	SerialUSB.flush();
	safeSystemReset(REBOOT_REPLY_MIN_WAIT_MS);
}
