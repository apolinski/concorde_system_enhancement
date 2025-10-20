var AP_Steering_Source;
(function (AP_Steering_Source) {
    AP_Steering_Source[AP_Steering_Source["None"] = 0] = "None";
    AP_Steering_Source[AP_Steering_Source["GPS"] = 1] = "GPS";
    AP_Steering_Source[AP_Steering_Source["WYPT"] = 2] = "WYPT";
    AP_Steering_Source[AP_Steering_Source["TACAN"] = 3] = "TACAN";
    AP_Steering_Source[AP_Steering_Source["VOR"] = 4] = "VOR";
    AP_Steering_Source[AP_Steering_Source["VOR2"] = 5] = "VOR2";
    AP_Steering_Source[AP_Steering_Source["ILST"] = 6] = "ILST";
    AP_Steering_Source[AP_Steering_Source["ILSN"] = 7] = "ILSN";
    AP_Steering_Source[AP_Steering_Source["INS"] = 8] = "INS";
})(AP_Steering_Source || (AP_Steering_Source = {}));
var AP_Lat_Mode;
(function (AP_Lat_Mode) {
    AP_Lat_Mode[AP_Lat_Mode["NONE"] = 0] = "NONE";
    AP_Lat_Mode[AP_Lat_Mode["HDG"] = 1] = "HDG";
    AP_Lat_Mode[AP_Lat_Mode["HTRK"] = 2] = "HTRK";
    AP_Lat_Mode[AP_Lat_Mode["GTRK"] = 3] = "GTRK";
    AP_Lat_Mode[AP_Lat_Mode["GSEL"] = 4] = "GSEL";
    AP_Lat_Mode[AP_Lat_Mode["ROLL"] = 5] = "ROLL";
    AP_Lat_Mode[AP_Lat_Mode["NAV_TCN"] = 6] = "NAV_TCN";
    AP_Lat_Mode[AP_Lat_Mode["NAV_INS"] = 7] = "NAV_INS";
    AP_Lat_Mode[AP_Lat_Mode["NAV_VOR"] = 8] = "NAV_VOR";
    AP_Lat_Mode[AP_Lat_Mode["NAV_GLIDE"] = 9] = "NAV_GLIDE";
    AP_Lat_Mode[AP_Lat_Mode["NAV_LAND"] = 10] = "NAV_LAND";
    AP_Lat_Mode[AP_Lat_Mode["TO_GA"] = 11] = "TO_GA";
})(AP_Lat_Mode || (AP_Lat_Mode = {}));
var AP_Vert_Mode;
(function (AP_Vert_Mode) {
    AP_Vert_Mode[AP_Vert_Mode["NONE"] = 0] = "NONE";
    AP_Vert_Mode[AP_Vert_Mode["ALT_HOLD"] = 1] = "ALT_HOLD";
    AP_Vert_Mode[AP_Vert_Mode["ALT_ACQ"] = 2] = "ALT_ACQ";
    AP_Vert_Mode[AP_Vert_Mode["PIT_IAS_HOLD"] = 3] = "PIT_IAS_HOLD";
    AP_Vert_Mode[AP_Vert_Mode["PIT_MACH_HOLD"] = 4] = "PIT_MACH_HOLD";
    AP_Vert_Mode[AP_Vert_Mode["MAX_CLIMB"] = 5] = "MAX_CLIMB";
    AP_Vert_Mode[AP_Vert_Mode["MAX_CRUISE"] = 6] = "MAX_CRUISE";
    AP_Vert_Mode[AP_Vert_Mode["VS_HOLD"] = 7] = "VS_HOLD";
    AP_Vert_Mode[AP_Vert_Mode["VSSEL"] = 8] = "VSSEL";
    AP_Vert_Mode[AP_Vert_Mode["PIT_HOLD"] = 9] = "PIT_HOLD";
    AP_Vert_Mode[AP_Vert_Mode["PITSEL"] = 10] = "PITSEL";
    AP_Vert_Mode[AP_Vert_Mode["GLIDE_HOLD"] = 11] = "GLIDE_HOLD";
    AP_Vert_Mode[AP_Vert_Mode["LAND_HOLD"] = 12] = "LAND_HOLD";
    AP_Vert_Mode[AP_Vert_Mode["TO_GA"] = 13] = "TO_GA";
    AP_Vert_Mode[AP_Vert_Mode["FLARE"] = 14] = "FLARE";
    AP_Vert_Mode[AP_Vert_Mode["SRS"] = 15] = "SRS";
})(AP_Vert_Mode || (AP_Vert_Mode = {}));
var AP_Long_Mode;
(function (AP_Long_Mode) {
    AP_Long_Mode[AP_Long_Mode["NONE"] = 0] = "NONE";
    AP_Long_Mode[AP_Long_Mode["IASHOLD"] = 1] = "IASHOLD";
    AP_Long_Mode[AP_Long_Mode["IASACQ"] = 2] = "IASACQ";
    AP_Long_Mode[AP_Long_Mode["MACHHOLD"] = 3] = "MACHHOLD";
    AP_Long_Mode[AP_Long_Mode["MACHSEL"] = 4] = "MACHSEL";
    AP_Long_Mode[AP_Long_Mode["LAND"] = 5] = "LAND";
    AP_Long_Mode[AP_Long_Mode["MAX_CLIMB"] = 6] = "MAX_CLIMB";
    AP_Long_Mode[AP_Long_Mode["MAX_CRUISE"] = 7] = "MAX_CRUISE";
    AP_Long_Mode[AP_Long_Mode["PIT_IAS_HOLD"] = 8] = "PIT_IAS_HOLD";
    AP_Long_Mode[AP_Long_Mode["PIT_MACH_HOLD"] = 9] = "PIT_MACH_HOLD";
    AP_Long_Mode[AP_Long_Mode["TO_GA"] = 10] = "TO_GA";
    AP_Long_Mode[AP_Long_Mode["IDLE"] = 11] = "IDLE";
})(AP_Long_Mode || (AP_Long_Mode = {}));
class A320_Neo_CDU_MainDisplay extends FMCMainDisplay {
    constructor() {
        super(...arguments);
        this._registered = false;
        this._forceNextAltitudeUpdate = false;
        this._lastUpdateAPTime = NaN;
        this.refreshFlightPlanCooldown = 0;
        this.updateAutopilotCooldown = 0;
        this._lastHasReachFlex = false;
        this._apMasterStatus = false;
        this._hasReachedTopOfDescent = false;
        this.maxCruiseFL = 600;
        this._apCooldown = 500;
        this._lastRequestedFLCModeWaypointIndex = -1;
        this._HDGToTRKDelta = 0;
        this.overTempLimitThreshold = false;
        this.wasStickMovedY = false;
        this.wasStickMovedX = false;
        this.isAutopilotActive = false;
        this.autopilotActivationTemporisationActive = false;
        this.deltavsValue = 5000;
        // this._BcHold = false;
        // this._TurbHold = false;
        // this._BcHold = false;
        // this._TogaHold = false;
        // this._GPSEnabled = false;
    }
    get templateID() { return "CONCORDE_FCU"; }
    get steeringSource() { return this._steeringSource; }
    get AP_Lat_Mode() { return this._AP_Lat_Mode; }
    get AP_Vert_Mode() { return this._AP_Vert_Mode; }
    get AP_Long_Mode() { return this._AP_Long_Mode; }
    connectedCallback() {
        super.connectedCallback();
        this.radioNav.init(NavMode.TWO_SLOTS);
        RegisterViewListener("JS_LISTENER_KEYEVENT", () => {
            console.log("JS_LISTENER_KEYEVENT registered.");
            RegisterViewListener("JS_LISTENER_FACILITY", () => {
                console.log("JS_LISTENER_FACILITY registered.");
                this._registered = true;
            }, true);
        });
    }
    Init() {
        super.Init();
        this.maxCruiseFL = 600;
        this.cruiseFlightLevel = 520;
        // this.needApproachToSwitchToNav = false;
        this.aircraftType = Aircraft.A320_Neo;
        this.defaultInputErrorMessage = "NOT ALLOWED";
        this.onDir = () => { CDUDirectToPage.ShowPage(this); };
        this.onProg = () => { CDUProgressPage.ShowPage(this); };
        this.onPerf = () => { CDUPerformancePage.ShowPage(this); };
        this.onInit = () => { CDUInitPage.ShowPage1(this); };
        this.onData = () => { CDUDataIndexPage.ShowPage(this); };
        this.onFpln = () => { CDUFlightPlanPage.ShowPage(this); };
        this.onRad = () => { CDUNavRadioPage.ShowPage(this); };
        this.onFuel = () => { CDUFuelPredPage.ShowPage(this); };
        let mcduStartPage = SimVar.GetSimVarValue("L:A320_NEO_CDU_START_PAGE", "number");
        if (mcduStartPage < 1) {
            CDUNavRadioPage.ShowPage(this);
        }
        else if (mcduStartPage === 10) {
            CDUDirectToPage.ShowPage(this);
        }
        else if (mcduStartPage === 20) {
            CDUProgressPage.ShowPage(this);
        }
        else if (mcduStartPage === 30) {
            CDUPerformancePage.ShowPage(this);
        }
        else if (mcduStartPage === 31) {
            CDUPerformancePage.ShowTAKEOFFPage(this);
        }
        else if (mcduStartPage === 32) {
            CDUPerformancePage.ShowCLBPage(this);
        }
        else if (mcduStartPage === 33) {
            CDUPerformancePage.ShowCRZPage(this);
        }
        else if (mcduStartPage === 34) {
            CDUPerformancePage.ShowDESPage(this);
        }
        else if (mcduStartPage === 35) {
            CDUPerformancePage.ShowAPPRPage(this);
        }
        else if (mcduStartPage === 40) {
            CDUInitPage.ShowPage1(this);
        }
        else if (mcduStartPage === 50) {
            CDUDataIndexPage.ShowPage(this);
        }
        else if (mcduStartPage === 60) {
            CDUFlightPlanPage.ShowPage(this);
        }
        else if (mcduStartPage === 70) {
            CDUNavRadioPage.ShowPage(this);
        }
        else if (mcduStartPage === 80) {
            CDUFuelPredPage.ShowPage(this);
        }
        ;
    }
    onFMCFlightPlanLoaded() {
        this.flightPlanManager.onCruisingAltitudeChanged = () => {
            if (this.flightPlanManager.getWaypoints().length > 0 && isFinite(this.flightPlanManager.cruisingAltitude)) {
                this.cruiseFlightLevel = Math.floor(this.flightPlanManager.cruisingAltitude / 100);
            }
        };
        this.flightPlanManager.onCruisingAltitudeChanged();
        this.updateFlyAssistantTakeOffEstimatedSpeed();
    }
    onPowerOn() {
        super.onPowerOn();
        this.InitVariables();
        this._setSlotOne();
    }
    InitVariables() {
        SimVar.SetSimVarValue("L:HF1_FREQ", "number", 2800);
        SimVar.SetSimVarValue("L:HF2_FREQ", "number", 2800);
        SimVar.SetSimVarValue("L:FUEL_AUTO_TRANSFER", "number", 1);
        SimVar.SetSimVarValue("L:THROTTLE_MASTER_SWITCH_1", "number", 2);
        SimVar.SetSimVarValue("L:THROTTLE_MASTER_SWITCH_2", "number", 2);
        SimVar.SetSimVarValue("L:THROTTLE_MASTER_SWITCH_3", "number", 2);
        SimVar.SetSimVarValue("L:THROTTLE_MASTER_SWITCH_4", "number", 2);
        SimVar.SetSimVarValue("L:ORIDE_9L", "number", 1);
        SimVar.SetSimVarValue("L:ORIDE_9R", "number", 1);
        SimVar.SetSimVarValue("L:ORIDE_11L", "number", 1);
        SimVar.SetSimVarValue("L:ORIDE_11R", "number", 1);
        SimVar.SetSimVarValue("L:ORIDE_5", "number", 1);
        SimVar.SetSimVarValue("L:ORIDE_7", "number", 1);
        SimVar.SetSimVarValue("L:Inlet_Valve_5", "number", 2);
        SimVar.SetSimVarValue("L:Inlet_Valve_7", "number", 2);
        SimVar.SetSimVarValue("L:Inlet_Valve_9L", "number", 2);
        SimVar.SetSimVarValue("L:Inlet_Valve_9R", "number", 2);
        SimVar.SetSimVarValue("L:Inlet_Valve_11L", "number", 2);
        SimVar.SetSimVarValue("L:Inlet_Valve_11R", "number", 2);
        SimVar.SetSimVarValue("L:OVERHEAD_HYD_SELECTOR", "number", 1);
        SimVar.SetSimVarValue("L:OVERHEAD_HYD_SELECTOR_2", "number", 1);
        SimVar.SetSimVarValue("L:HYD_Selector_A", "number", 1);
        SimVar.SetSimVarValue("L:HYD_Selector_B", "number", 1);
        SimVar.SetSimVarValue("L:HYD_Selector_C", "number", 1);
        SimVar.SetSimVarValue("L:HYD_Selector_D", "number", 1);
        SimVar.SetSimVarValue("L:LANE_A", "number", 1);
        SimVar.SetSimVarValue("L:LANE_B", "number", 1);
        SimVar.SetSimVarValue("L:LANE_A_B", "number", 1);
        SimVar.SetSimVarValue("L:LANE_B_B", "number", 1);
        SimVar.SetSimVarValue("L:Fuel_Heater1", "number", 2);
        SimVar.SetSimVarValue("L:Fuel_Heater2", "number", 2);
        SimVar.SetSimVarValue("L:Fuel_Heater3", "number", 2);
        SimVar.SetSimVarValue("L:Fuel_Heater4", "number", 2);
        SimVar.SetSimVarValue("L:Sec_Air_DoorsA", "number", 2);
        SimVar.SetSimVarValue("L:Sec_Air_DoorsB", "number", 2);
        SimVar.SetSimVarValue("L:Sec_Air_DoorsC", "number", 2);
        SimVar.SetSimVarValue("L:Sec_Air_DoorsD", "number", 2);
        SimVar.SetSimVarValue("L:FLYOVER_SELECTOR", "number", 1);
        SimVar.SetSimVarValue("L:Hi_Low_Switch", "number", 2);
        SimVar.SetSimVarValue("L:SYS1_Valve_Relief", "number", 2);
        SimVar.SetSimVarValue("L:SYS1_Switch", "number", 1);
        SimVar.SetSimVarValue("L:SYS2_Switch", "number", 0);
        SimVar.SetSimVarValue("L:SYS1_Valve", "number", 1);
        SimVar.SetSimVarValue("L:SYS2_Valve", "number", 1);
        SimVar.SetSimVarValue("L:ADC_1_POWER", "number", 1);
        SimVar.SetSimVarValue("L:ADC_2_POWER", "number", 1);
        SimVar.SetSimVarValue("L:Pump_Switch_Tank9", "number", 2);
        SimVar.SetSimVarValue("L:Pump_Switch_Tank9B", "number", 2);
        SimVar.SetSimVarValue("L:Pump_Switch_Tank10", "number", 2);
        SimVar.SetSimVarValue("L:Pump_Switch_Tank10B", "number", 2);
        SimVar.SetSimVarValue("L:DE_AIR_SWITCH", "number", 2);
        SimVar.SetSimVarValue("L:DE_AIR_SWITCHB", "number", 2);
        SimVar.SetSimVarValue("L:TANK11_HYD", "number", 2);
        SimVar.SetSimVarValue("L:TANK11_HYD1", "number", 2);
        SimVar.SetSimVarValue("L:Fuel_Pump_Switch_A", "number", 0);

        // SimVar.SetSimVarValue("L:ELEVON_GREEN_BLUE", "number", 2);
        // SimVar.SetSimVarValue("L:ELEVON_GREEN_BLUE_INNER", "number", 2);
        // SimVar.SetSimVarValue("L:RUDDER_GREEN_BLUE", "number", 2);
        SimVar.SetSimVarValue("L:ENG1_2_Limiter", "number", 1);
        SimVar.SetSimVarValue("L:ENG3_4_FF_Limiter", "number", 1);
    }
    onUpdate(_deltaTime) {
        super.onUpdate(_deltaTime);
        this.check_AP_Lat_Mode();
        this.check_AP_Long_Mode();
        this.check_AP_Vert_Mode();
        this.checkSteeringSource();
        this.steeringControlLoop();
        this.update_autopilot();
        this.check_ap_transitions();
        this.check_overspeed();
		this.check_glideAPdisc();
        this.check_autoland();
        this.checkInFlightReverse();
        this.checkMWSWarnings();
        this.check_SRS();
    }
    check_overspeed() {
        let overspeed = (Simplane.getIndicatedSpeed() - this.getMaxClimbSpeed()) > 10;
        if (Simplane.getAltitude() > 32000) {
            overspeed = (Simplane.getMachSpeed() - this.getSuperCruiseSpeed()) > 0.03;
        }
        if (SimVar.GetSimVarValue("TOTAL AIR TEMPERATURE", "celsius") > 130) {
            overspeed = 1;
        }
        if(!overspeed) {
            SimVar.SetSimVarValue("L:OVERSPEED_CANCEL", "Bool", 0);
        }
        SimVar.SetSimVarValue("L:CONCORDE_ENVELOPE_LIMITS", "knots", this.getMaxClimbSpeed());
        SimVar.SetSimVarValue("L:CONCORDE_ENVELOPE_LIMITS_M", "mach", this.getSuperCruiseSpeed());
        if (overspeed && SimVar.GetSimVarValue("L:OVERSPEED_CANCEL", "Bool") === 0) {
            SimVar.SetSimVarValue("L:CONCORDE_OVERSPEED_WARNING", "boolean", true);
        }
        else {
            SimVar.SetSimVarValue("L:CONCORDE_OVERSPEED_WARNING", "boolean", false);
        }
    }
    setSteeringSource(source) {
        if (this.steeringSource !== source) {
            this._steeringSource = source;
            SimVar.SetSimVarValue("L:AP_STEERING_SOURCE", "number", this.steeringSource);
        }
    }
    checkSteeringSource() {
        this._steeringSource = SimVar.GetSimVarValue("L:AP_STEERING_SOURCE", "number");
        switch (this._steeringSource) {
            case 0:
                this.setSteeringSource(AP_Steering_Source.None);
                break;
            case 1:
                this.setSteeringSource(AP_Steering_Source.GPS);
                break;
            case 2:
                this.setSteeringSource(AP_Steering_Source.WYPT);
                break;
            case 3:
                this.setSteeringSource(AP_Steering_Source.TACAN);
                break;
            case 4:
                this.setSteeringSource(AP_Steering_Source.VOR);
                break;
            case 5:
                this.setSteeringSource(AP_Steering_Source.VOR2);
                break;
            case 7:
                this.setSteeringSource(AP_Steering_Source.ILSN);
                break;
            case 8:
                this.setSteeringSource(AP_Steering_Source.INS);
                break;
        }
    }

	 steeringControlLoop() {
        let hasFlightplan = Simplane.getAutopilotGPSActive();
        let apprCaptured = Simplane.getAutoPilotAPPRCaptured();
		let apNavIndex = 1;
		let navid = 0;
        let vor = this.radioNav.getBestVORBeacon();
        switch (this.steeringSource) {
            case AP_Steering_Source.None:
                this.Set_GPS_On();
                this.Set_TCN_Off();
                break;
            case AP_Steering_Source.GPS:
					 this.Set_TCN_Off();
					//   Simplane.setAutoPilotSelectedNav(1);
                    if (vor.id > 0) {
                        navid = vor.id;
                    }
                if (navid > 0) {
                    apNavIndex = navid;
                    if (apprCaptured || !hasFlightplan) {
						this.Set_GPS_Off();
                    }
					else{this.Set_GPS_On(); }
                }
				else{this.Set_GPS_On(); }
                break;
            case AP_Steering_Source.WYPT:
					 this.Set_TCN_Off();
					//   Simplane.setAutoPilotSelectedNav(1);
                    if (vor.id > 0) {
                        navid = vor.id;
                    }
                if (navid > 0) {
                    apNavIndex = navid;
                    if (apprCaptured || !hasFlightplan) {
						this.Set_GPS_Off();
                    }
					else{this.Set_GPS_On(); }
                }
				else{this.Set_GPS_On(); }
                break;
            case AP_Steering_Source.TACAN:
                this.Set_GPS_Off();
                this.Set_TCN_On();
                Simplane.setAutoPilotSelectedNav(1);
                break;
            case AP_Steering_Source.VOR:
                this.Set_GPS_Off();
                this.Set_TCN_Off();
                Simplane.setAutoPilotSelectedNav(1);
                break;
            case AP_Steering_Source.VOR2:
                this.Set_GPS_Off();
                this.Set_TCN_Off();
                Simplane.setAutoPilotSelectedNav(2);
                break;
            case AP_Steering_Source.INS:
                this.Set_GPS_Off();
                this.Set_TCN_Off();
                break;
        }
        // if (this.isStrgManaged) { this.ToggleNavManagedOn(); }
    }
    Set_GPS_On() {
        if (!SimVar.GetSimVarValue("GPS DRIVES NAV1", "Bool")) {
            SimVar.SetSimVarValue("GPS DRIVES NAV1", "Bool", true);
        }
    }
    Set_GPS_Off() {
        if (SimVar.GetSimVarValue("GPS DRIVES NAV1", "Bool")) {
            SimVar.SetSimVarValue("GPS DRIVES NAV1", "Bool", false);
        }
    }
    Set_TCN_On() {
        if (!SimVar.GetSimVarValue("TACAN DRIVES NAV1", "Bool")) {
            SimVar.SetSimVarValue("TACAN DRIVES NAV1", "Bool", true);
        }
    }
    Set_TCN_Off() {
        if (SimVar.GetSimVarValue("TACAN DRIVES NAV1", "Bool")) {
            SimVar.SetSimVarValue("TACAN DRIVES NAV1", "Bool", false);
        }
    }
    set_AP_Lat_Mode(mode) {
        if (this.AP_Lat_Mode !== mode) {
            this._AP_Lat_Mode = mode;
            SimVar.SetSimVarValue("L:AP_LAT_MODE", "number", this.AP_Lat_Mode);
        }
    }
    check_AP_Lat_Mode() {
        this._AP_Lat_Mode = SimVar.GetSimVarValue("L:AP_LAT_MODE", "number");
        switch (this._AP_Lat_Mode) {
            case 0:
                this.set_AP_Lat_Mode(AP_Lat_Mode.NONE);
                this.setSteeringSource(AP_Steering_Source.GPS);
                this.ap_lat_mode = "NONE";
                break;
            case 1:
                this.set_AP_Lat_Mode(AP_Lat_Mode.HDG);
                this.setSteeringSource(AP_Steering_Source.GPS);
                this.ap_lat_mode = "HDG";
                break;
            case 2:
                this.set_AP_Lat_Mode(AP_Lat_Mode.HTRK);
                this.setSteeringSource(AP_Steering_Source.GPS);
                this.ap_lat_mode = "HDGTRK";
                break;
            case 3:
                this.set_AP_Lat_Mode(AP_Lat_Mode.GTRK);
                this.setSteeringSource(AP_Steering_Source.GPS);
                this.ap_lat_mode = "GTRK";
                break;
            case 4:
                this.set_AP_Lat_Mode(AP_Lat_Mode.GSEL);
                this.setSteeringSource(AP_Steering_Source.GPS);
                this.ap_lat_mode = "GSEL";
                break;
            case 5:
                this.set_AP_Lat_Mode(AP_Lat_Mode.ROLL);
                this.setSteeringSource(AP_Steering_Source.GPS);
                this.ap_lat_mode = "ROLL";
                break;
            case 7:
                this.set_AP_Lat_Mode(AP_Lat_Mode.NAV_INS);
                this.setSteeringSource(AP_Steering_Source.GPS);
                this.ap_lat_mode = "NAV INS";
                break;
            case 8:
                this.set_AP_Lat_Mode(AP_Lat_Mode.NAV_VOR);
                if (Simplane.getAutoPilotNavSelected() === 1) {
                    this.setSteeringSource(AP_Steering_Source.VOR);
                    this.ap_lat_mode = "NAV VOR";
                }
                if (Simplane.getAutoPilotNavSelected() === 2) {
                    this.setSteeringSource(AP_Steering_Source.VOR2);
                    this.ap_lat_mode = "NAV VOR2";
                }
                break;
            case 9:
                this.set_AP_Lat_Mode(AP_Lat_Mode.NAV_GLIDE);
                this.setSteeringSource(AP_Steering_Source.ILSN);
                this.set_AP_Vert_Mode(AP_Vert_Mode.GLIDE_HOLD);
                this.ap_lat_mode = "NAV GLIDE";
                break;
            case 10:
                this.set_AP_Lat_Mode(AP_Lat_Mode.NAV_LAND);
                if(this.AP_Vert_Mode !== AP_Vert_Mode.FLARE) {
                    this.set_AP_Vert_Mode(AP_Vert_Mode.LAND_HOLD);
                }
                this.setSteeringSource(AP_Steering_Source.ILSN);
                this.ap_lat_mode = "NAV LAND";
                break;
            case 11:
                this.set_AP_Lat_Mode(AP_Lat_Mode.TO_GA);
                this.setSteeringSource(AP_Steering_Source.GPS);
                this.set_AP_Vert_Mode(AP_Vert_Mode.TO_GA);
                this.set_AP_Long_Mode(AP_Long_Mode.TO_GA);
                this.ap_lat_mode = "TOGA";
                break;
        }
    }
    set_AP_Vert_Mode(mode) {
        if (this.AP_Vert_Mode !== mode) {
            this._AP_Vert_Mode = mode;
            SimVar.SetSimVarValue("L:AP_VERT_MODE", "number", this.AP_Vert_Mode);
        }
    }
    check_AP_Vert_Mode() {
        this._AP_Vert_Mode = SimVar.GetSimVarValue("L:AP_VERT_MODE", "number");
        switch (this._AP_Vert_Mode) {
            case 0:
                this.set_AP_Vert_Mode(AP_Vert_Mode.NONE);
                this.ap_vert_mode = "NONE";
                break;
            case 1:
                this.set_AP_Vert_Mode(AP_Vert_Mode.ALT_HOLD);
                this.ap_vert_mode = "ALT HOLD";
                break;
            case 2:
                this.set_AP_Vert_Mode(AP_Vert_Mode.ALT_ACQ);
                this.ap_vert_mode = "ALT ACQ";
                break;
            case 3:
                this.set_AP_Vert_Mode(AP_Vert_Mode.PIT_IAS_HOLD);
                this.ap_vert_mode = "PIT IAS HOLD";
                break;
            case 4:
                this.set_AP_Vert_Mode(AP_Vert_Mode.PIT_MACH_HOLD);
                this.ap_vert_mode = "PIT MACH HOLD";
                break;
            case 5:
                this.set_AP_Vert_Mode(AP_Vert_Mode.MAX_CLIMB);
                this.ap_vert_mode = "MAX CLIMB";
                break;
            case 6:
                this.set_AP_Vert_Mode(AP_Vert_Mode.MAX_CRUISE);
                this.ap_vert_mode = "MAX CRUISE";
                break;
            case 7:
                this.set_AP_Vert_Mode(AP_Vert_Mode.VS_HOLD);
                this.ap_vert_mode = "VS HOLD";
                break;
            case 9:
                this.set_AP_Vert_Mode(AP_Vert_Mode.PIT_HOLD);
                this.ap_vert_mode = "PIT HOLD";
                break;
            case 11:
                this.set_AP_Vert_Mode(AP_Vert_Mode.GLIDE_HOLD);
                this.ap_vert_mode = "GLIDE HOLD";
                break;
            case 12:
                this.set_AP_Vert_Mode(AP_Vert_Mode.LAND_HOLD);
                this.ap_vert_mode = "LAND HOLD";
                break;
            case 13:
                this.set_AP_Vert_Mode(AP_Vert_Mode.TO_GA);
                this.ap_vert_mode = "TOGA";
                break;
            case 14:
                this.set_AP_Vert_Mode(AP_Vert_Mode.FLARE);
                this.ap_vert_mode = "FLARE";
                break;
            case 15:
                this.set_AP_Vert_Mode(AP_Vert_Mode.SRS);
                this.ap_vert_mode = "SRS";
                break;
        }
    }
    set_AP_Long_Mode(mode) {
        if (this.AP_Long_Mode !== mode) {
            this._AP_Long_Mode = mode;
            SimVar.SetSimVarValue("L:AP_LONG_MODE", "number", this.AP_Long_Mode);
        }
    }
    check_AP_Long_Mode() {
        this._AP_Long_Mode = SimVar.GetSimVarValue("L:AP_LONG_MODE", "number");
        switch (this._AP_Long_Mode) {
            case 0:
                this.set_AP_Long_Mode(AP_Long_Mode.NONE);
                this.ap_long_mode = "NONE";
                break;
            case 1:
                this.set_AP_Long_Mode(AP_Long_Mode.IASHOLD);
                this.ap_long_mode = "IAS HOLD";
                break;
            case 2:
                this.set_AP_Long_Mode(AP_Long_Mode.IASACQ);
                this.ap_long_mode = "IAS ACQ";
                break;
            case 3:
                this.set_AP_Long_Mode(AP_Long_Mode.MACHHOLD);
                this.ap_long_mode = "MACH HOLD";
                break;
            case 4:
                this.set_AP_Long_Mode(AP_Long_Mode.MACHSEL);
                this.ap_long_mode = "MACH SELECTED";
                break;
            case 5:
                this.set_AP_Long_Mode(AP_Long_Mode.LAND);
                this.ap_long_mode = "LAND";
                break;
            case 6:
                this.set_AP_Long_Mode(AP_Long_Mode.MAX_CLIMB);
                this.ap_long_mode = "MAX CLIMB";
                break;
            case 7:
                this.set_AP_Long_Mode(AP_Long_Mode.MAX_CRUISE);
                this.ap_long_mode = "MAX CRUISE";
                break;
            case 8:
                this.set_AP_Long_Mode(AP_Long_Mode.PIT_IAS_HOLD);
                this.ap_long_mode = "PIT IAS HOLD";
                break;
            case 9:
                this.set_AP_Long_Mode(AP_Long_Mode.PIT_MACH_HOLD);
                this.ap_long_mode = "PIT MACH HOLD";
                break;
            case 10:
                this.set_AP_Long_Mode(AP_Long_Mode.TO_GA);
                this.ap_long_mode = "TOGA";
                break;
            case 11:
                this.set_AP_Long_Mode(AP_Long_Mode.IDLE);
                this.ap_long_mode = "IDLE";
                break;
        }
    }
    update_autopilot() {
        this.checkBugValues();
        switch (this.AP_Lat_Mode) {
            case AP_Lat_Mode.NONE:
                this.set_AP_Lat_Off();
                this.ap_lat_value = "";
                break;
            case AP_Lat_Mode.ROLL:
                this.set_AP_Lat_Off();
                this.setBankOn();
                break;
            case AP_Lat_Mode.HDG:
                this.setHdgOn();
                if (!this._hdgHold) {
                    SimVar.SetSimVarValue("AUTOPILOT HEADING LOCK DIR", "degrees", Simplane.getHeadingMagnetic())
                    this._hdgHold = true
                }
                this.ap_lat_value = "";
                break;
            case AP_Lat_Mode.HTRK:
                this.setHdgOn();
                let HDGInput;
                if(SimVar.GetSimVarValue("L:XMLVAR_Autopilot_2_Status", "Bool")){
                    if(SimVar.GetSimVarValue("L:COMP_HSI_FO", "Bool")){
                        HDGInput = SimVar.GetSimVarValue("L:HDG_AP_VALUE2", "degrees");
                    }
                    else {
                        HDGInput = SimVar.GetSimVarValue("L:HDG_AP_VALUE", "degrees");
                    }
                }
                else{
                    if(SimVar.GetSimVarValue("L:COMP_HSI", "Bool")){
                        HDGInput = SimVar.GetSimVarValue("L:HDG_AP_VALUE2", "degrees");
                    }
                    else {
                        HDGInput = SimVar.GetSimVarValue("L:HDG_AP_VALUE", "degrees");
                    }
                }
                if(SimVar.GetSimVarValue("L:GPS_DRIVES_NAV", "Bool")==true){
                    if(SimVar.GetSimVarValue("L:XMLVAR_TRK_FPA_MODE_ACTIVE", "Bool")==true){
                        SimVar.SetSimVarValue("AUTOPILOT HEADING LOCK DIR", "degrees", HDGInput+(SimVar.GetSimVarValue("PLANE HEADING DEGREES MAGNETIC", "degrees")-SimVar.GetSimVarValue("GPS GROUND TRUE TRACK", "degrees")));
                    }
                    else{
                        SimVar.SetSimVarValue("AUTOPILOT HEADING LOCK DIR", "degrees", HDGInput+(SimVar.GetSimVarValue("PLANE HEADING DEGREES MAGNETIC", "degrees")-SimVar.GetSimVarValue("PLANE HEADING DEGREES TRUE", "degrees")));
                    }
                }
                else{
                    if(SimVar.GetSimVarValue("L:XMLVAR_TRK_FPA_MODE_ACTIVE", "Bool")==true){
                        SimVar.SetSimVarValue("AUTOPILOT HEADING LOCK DIR", "degrees", HDGInput+(SimVar.GetSimVarValue("PLANE HEADING DEGREES MAGNETIC", "degrees")-SimVar.GetSimVarValue("GPS GROUND MAGNETIC TRACK", "degrees")));
                    }
                    else{
                        SimVar.SetSimVarValue("AUTOPILOT HEADING LOCK DIR", "degrees", HDGInput);
                    }
                }
                break;
            case AP_Lat_Mode.NAV_INS:
                if(SimVar.GetSimVarValue("L:INS_AUTO_MAN", "Bool")==false){
                    this.setNavOn();
                    this.ap_lat_value = "FMC TRK";
                }
                else{
                    this.setNavOff();
                    this.setHdgOn();
                    SimVar.SetSimVarValue("AUTOPILOT HEADING LOCK DIR", "degrees", SimVar.GetSimVarValue("L:CIVA_HDG", "degrees"));
                    this.ap_lat_value = "CIVA TRK";
                }
                break;
            case AP_Lat_Mode.NAV_VOR:
                this.setNavOn();
                this.ap_lat_value = "";
                break;
            case AP_Lat_Mode.NAV_VOR2:
                this.setNavOn();
                this.ap_lat_value = "";
                break;
            case AP_Lat_Mode.NAV_TCN:
                this.setNavOn();
                this.ap_lat_value = "";
                break;
            case AP_Lat_Mode.NAV_GLIDE:
                this.setAppOn();
                this.ap_lat_value = "";
                break;
            case AP_Lat_Mode.NAV_LAND:
                this.ap_lat_value = "";
                break;
            case AP_Lat_Mode.TO_GA:
                this.setHdgOn();
                SimVar.SetSimVarValue("AUTOPILOT HEADING LOCK DIR", "degrees", Simplane.getHeadingMagnetic());
                this.ap_lat_value = "";
                break;
        }
        switch (this.AP_Vert_Mode) {
            case AP_Vert_Mode.NONE:
                this.set_AP_Vert_Off();
                this.ap_vert_value = "";
                break;
            case AP_Vert_Mode.ALT_HOLD:
                this.setRAltOff();
                this.setAltOn();
                if (!this._altHold) {
                    if (parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) < SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")+100 && parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) > SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")-100) {
                        this.SetAltVal(parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")));
                        this._altval=parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet"));
                    }
                    else {
                        this.SetAltVal(Simplane.getAltitude());
                        this._altval=parseInt(Simplane.getAltitude());
                    }
                    this._altHold = true;
                }
                this.ap_vert_value = this._altval + " ft";
                break;
            case AP_Vert_Mode.PIT_IAS_HOLD:
                if (!this._pitiasHold) {
                    SimVar.SetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots", parseInt(Simplane.getIndicatedSpeed()));
                    this._pitiasHold = true;
                }
                this.SetIasVal(SimVar.GetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots"));
                this.setRAltOff();
                this.setAltOff();
                this.setVsOn();
                this.apply_pit_ias_hold_values();
                this.ap_vert_value = parseInt(SimVar.GetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots")) + " KT";
                if (parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) < SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")+100 && parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) > SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")-100) {
                    this.set_AP_Vert_Mode(AP_Vert_Mode.ALT_HOLD);
                }
                break;
            case AP_Vert_Mode.ALT_ACQ:
                SimVar.SetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots", SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots"));
                this._pitiasHold = true;
                this.setRAltOff();
                this.setAltOff();
                this.setVsOn();
                this.apply_pit_ias_hold_values();
                // this.apply_alt_delta_values(3000, 1000);
                this.ap_vert_value = parseInt(SimVar.GetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots")) + " KT";
                if (parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) < SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")+100 && parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) > SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")-100) {
                    this.set_AP_Vert_Mode(AP_Vert_Mode.ALT_HOLD);
                }
                break;
           case AP_Vert_Mode.PIT_MACH_HOLD:
                if (!this._pitMachHold) {
                    SimVar.SetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach", Simplane.getMachSpeed());
                    this._pitMachHold = true;
                }
                this.SetMachVal(SimVar.GetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach"));
                this.setRAltOff();
                this.setAltOff();
                this.setVsOn();
                this.apply_pit_mach_hold_values();
                this.ap_vert_value = SimVar.GetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach").toFixed(2) + " M";
                if (parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) < SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")+100 && parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) > SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")-100) {
                    this.set_AP_Vert_Mode(AP_Vert_Mode.ALT_HOLD);
                }
                break;
            case AP_Vert_Mode.MAX_CLIMB:
                this.set_AP_Long_Mode(AP_Long_Mode.MAX_CLIMB);
                this.setRAltOff();
                this.setAltOff();
                this.setVsOn();
                this.apply_max_climb_values();
                this.ap_vert_value = parseInt(Simplane.getVerticalSpeed()) + " ft/min";
                break;
            case AP_Vert_Mode.MAX_CRUISE:
                this.set_AP_Long_Mode(AP_Long_Mode.MAX_CRUISE);
                this.setRAltOff();
                this.setAltOff();
                this.setVsOn();
                this.apply_max_cruise_values();
                this.ap_vert_value = parseInt(Simplane.getVerticalSpeed()) + " ft/min";
                break;
            case AP_Vert_Mode.VS_HOLD:
                this.setAltOff();
                this.setVsOn();
                if (!this._vsHold) {
                    SimVar.SetSimVarValue("L:AP_VS_SEL_VALUE", "feet per minute", parseInt(Simplane.getVerticalSpeed()));
                    this._vsHold = true;
                }
                this.SetVsVal(SimVar.GetSimVarValue("L:AP_VS_SEL_VALUE", "feet per minute"));
                let vsval = SimVar.GetSimVarValue("L:AP_VS_SEL_VALUE", "feet per minute");
                if (vsval < 0) { this.apply_alt_delta_values(-vsval, 1000); }
                else { this.apply_alt_delta_values(vsval, 1000); }
                this.ap_vert_value = SimVar.GetSimVarValue("L:AP_VS_SEL_VALUE", "feet per minute") + " ft/min";
                if (parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) < SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")+100 && parseInt(SimVar.GetSimVarValue("INDICATED ALTITUDE", "feet")) > SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet")-100) {
                    this.set_AP_Vert_Mode(AP_Vert_Mode.ALT_HOLD);
                }
                break;
            case AP_Vert_Mode.PIT_HOLD:
                this.setAltOff();
                this.setVsOn();
                if (!this._pitHold) {
                    SimVar.SetSimVarValue("L:AP_VS_SEL_VALUE", "feet per minute", parseInt(Simplane.getVerticalSpeed()));
                    this._pitHold = true;
                }
                this.SetVsVal(SimVar.GetSimVarValue("L:AP_VS_SEL_VALUE", "feet per minute"));
                let pitval = SimVar.GetSimVarValue("L:AP_VS_SEL_VALUE", "feet per minute");
                if (pitval < 0) { this.apply_alt_delta_values(-pitval, 1000); }
                else { this.apply_alt_delta_values(pitval, 1000); }
                this.ap_vert_value = "";
                break;
            case AP_Vert_Mode.GLIDE_HOLD:
                if (SimVar.GetSimVarValue("AUTOPILOT GLIDESLOPE HOLD", "Bool")) {
                    this.setAltOff();
                }
                this.ap_vert_value = "";
                break;
            case AP_Vert_Mode.LAND_HOLD:
                if (SimVar.GetSimVarValue("AUTOPILOT GLIDESLOPE HOLD", "Bool")) {
                    this.setAltOff();
                }
                this.setAppOn();
                this.ap_vert_value = "";
                break;
            case AP_Vert_Mode.TO_GA:
                this.setRAltOff();
                this.setAltOn();
                this.setVsOn();
                this.apply_alt_delta_values(3000, 1000);
                this.SetAltVal(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet"));
                this.ap_vert_value = "";
                break;
            case AP_Vert_Mode.FLARE:
                this.setAppOff();
                this.setVsOn();
                this.flare_constant(-350);
                this.ap_vert_value = "";
                break;
            case AP_Vert_Mode.SRS:
                this.ap_vert_value = "";
                break;
        }
        switch (this.AP_Long_Mode) {
            case AP_Long_Mode.NONE:
                this.set_AP_Long_Off();
                break;
            case AP_Long_Mode.IASHOLD:
                this.setIasOn();
                if (!this._iasHold) {
                    SimVar.SetSimVarValue("L:AP_IAS_VAL", "knots", parseInt(Simplane.getIndicatedSpeed()));
                    this._iasHold = true;
                }
                this.SetIasVal(SimVar.GetSimVarValue("L:AP_IAS_VAL", "knots"));
                this.ap_long_value = parseInt(SimVar.GetSimVarValue("L:AP_IAS_VAL", "knots")) + " KT";
                break;
            case AP_Long_Mode.PIT_IAS_HOLD:
                this.setIasOn();
                if (!this._pitiasHold) {
                    SimVar.SetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots", parseInt(Simplane.getIndicatedSpeed()));
                    this._pitiasHold = true;
                }
                this.SetIasVal(SimVar.GetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots"));
                this.ap_long_value = parseInt(SimVar.GetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots")) + " KT";
                break;
            case AP_Long_Mode.IASACQ:
                if(this.AP_Vert_Mode === AP_Vert_Mode.ALT_ACQ && Simplane.getAltitude() < SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") - 1000){
                    this.setIasOn();
                    SimVar.SetSimVarValue("K:AP_SPD_VAR_SET", "knots", Simplane.getIndicatedSpeed()+20);
                }
                else if(this.AP_Vert_Mode === AP_Vert_Mode.ALT_ACQ && Simplane.getAltitude() > SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") + 1000){
                    this.setIasOn();
                    SimVar.SetSimVarValue("K:AP_SPD_VAR_SET", "knots", Simplane.getIndicatedSpeed()-20);
                }
                else{
                    this.setIasOn();
                    SimVar.SetSimVarValue("K:AP_SPD_VAR_SET", "knots", parseInt(SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots")));
                }
                this.ap_long_value = SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots").toFixed(0) + " KT";
                if (this.AP_Vert_Mode != AP_Vert_Mode.ALT_ACQ && parseInt(Simplane.getIndicatedSpeed()) === SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots")) {
                    this.set_AP_Long_Mode(AP_Long_Mode.IASHOLD);
                }
                break;
            case AP_Long_Mode.MAX_CLIMB:
                if (Simplane.getAltitude() < parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet"))) {
                    if (Simplane.getAltitude() <= 32000) {
                        this.setIasOn();
                        SimVar.SetSimVarValue("K:AP_SPD_VAR_SET", "knots", parseInt(this.getMaxClimbSpeed())+15);
                        this.ap_long_value = parseInt(this.getMaxClimbSpeed()) + " KT";
                    }
                    else {
                        this.setMachOn();
                        SimVar.SetSimVarValue("K:AP_MACH_VAR_SET", "mach", 15 + this.getSuperCruiseSpeed() * 100 + (parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") - Simplane.getAltitude()) >= 500 ? 3 : 0));
                        this.ap_long_value = (this.getSuperCruiseSpeed()).toFixed(2) + " M";
                    }
                }
                else {
                    if (Simplane.getAltitude() <= 32000) {
                        this.setIasOn();
                        SimVar.SetSimVarValue("K:AP_SPD_VAR_SET", "knots", parseInt(this.getMaxClimbSpeed()));
                        this.ap_long_value = parseInt(this.getMaxClimbSpeed()) + " KT";
                    }
                    else {
                        this.setMachOn();
                        SimVar.SetSimVarValue("K:AP_MACH_VAR_SET", "mach", this.getSuperCruiseSpeed() * 100 + (parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") - Simplane.getAltitude()) >= 500 ? 3 : 0));
                        this.ap_long_value = (this.getSuperCruiseSpeed()).toFixed(2) + " M";
                    }
                }
                break;
            case AP_Long_Mode.MACHHOLD:
                this.setMachOn();
                if (!this._MachHold) {
                    SimVar.SetSimVarValue("L:AP_MACH_VALUE", "mach", Simplane.getMachSpeed());
                    this._MachHold = true;
                }
                this.SetMachVal(SimVar.GetSimVarValue("L:AP_MACH_VALUE", "mach"));
                this.ap_long_value = SimVar.GetSimVarValue("L:AP_MACH_VALUE", "mach").toFixed(2) + " M";
                break;
            case AP_Long_Mode.PIT_MACH_HOLD:
                this.setMachOn();
                if (!this._pitMachHold) {
                    SimVar.SetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach", Simplane.getMachSpeed());
                    this._pitMachHold = true;
                }
                this.SetMachVal(SimVar.GetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach"));
                this.ap_long_value = SimVar.GetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach").toFixed(2) + " M";
                break;
            case AP_Long_Mode.MAX_CRUISE:
                this.setMachOn();
                // let deltaAltitude = parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") - Simplane.getAltitude());
                // SimVar.SetSimVarValue("K:AP_MACH_VAR_SET_EX1", "mach", 2+(this.getSuperCruiseSpeed() * 1000000 < 2000000 ? this.getSuperCruiseSpeed() * 1000000 : 2000000) + (deltaAltitude >= 500 ? 30000 : (deltaAltitude < 0 ? 0 : deltaAltitude / 500 * 30000)));
                this.SetMachVal(2.04);
                // this.ap_long_value = (this.getSuperCruiseSpeed() < 2 ? this.getSuperCruiseSpeed() : 2).toFixed(2) + " M";
                this.ap_long_value = "2.04 M";
                break;
            case AP_Long_Mode.MACHSEL:
                let mach = SimVar.GetSimVarValue("L:MACH_AP_VALUE", "mach");
                this.setMachOn();
                SimVar.SetSimVarValue("K:AP_MACH_VAR_SET", "mach", mach * 100);
                this.ap_long_value = ""
                break;
            case AP_Long_Mode.LAND:
                this.setIasOn();
                SimVar.SetSimVarValue("K:AP_SPD_VAR_SET", "knots", parseInt(SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots")));
                this.ap_long_value = SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots").toFixed(0) + " KT";
                break;
            case AP_Long_Mode.TO_GA:
                this.setIasOn();
                SimVar.SetSimVarValue("L:IAS_AP_VALUE", "knots", 250);
                this.SetIasVal(SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots"));
                this.ap_long_value = SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots").toFixed(0) + " KT";
                break;
            case AP_Long_Mode.IDLE:
                this.setIasOn();
                SimVar.SetSimVarValue("K:AP_SPD_VAR_SET", "knots", 0);
                this.ap_long_value = "";
                break;
        }
        // if(!Simplane.getAutoPilotThrottleArmed(0)){
        // this.set_AP_Long_Mode(AP_Long_Mode.NONE);
        // }
        // if (!Simplane.getAutoPilotActive(0)) {
        // this.set_AP_Lat_Mode(AP_Lat_Mode.NONE)
        // this.set_AP_Vert_Mode(AP_Vert_Mode.NONE)
        // }
    }
    apply_alt_delta_values(val, deltatarget) {
        let delta = parseInt(Utils.Clamp(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet"), 0, 99000) - Simplane.getAltitude());
        if (delta >= 0 && delta < deltatarget) {
            let fpm = this.getInterpolatedVsSpeed(0, deltatarget, 0, val, delta)
            this.SetVsVal(fpm);
            return fpm;
        }
        else if (delta >= deltatarget) {
            this.SetVsVal(val);
            return val;
        }
        else if (delta < 0 && delta > -deltatarget) {
            let fpm = this.getInterpolatedVsSpeed(0, -deltatarget, 0, -val, delta)
            this.SetVsVal(fpm);
            return fpm;
        }
        else if (delta <= -deltatarget) {
            this.SetVsVal(-val);
            return -val;
        }
    }
    apply_max_climb_values() {
        if (Simplane.getMachSpeed() >= 1.981 && this.getSuperCruiseSpeed() >= 1.981) {
            this.set_AP_Vert_Mode(AP_Vert_Mode.MAX_CRUISE);
            this.apply_max_cruise_values();
        }
        else if (Simplane.getAltitude() <= 32000) {
            let deltaAltitude = parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") - Simplane.getAltitude());
            let deltaSpeed = parseInt(this.getMaxClimbSpeed() - Simplane.getIndicatedSpeed()) - 10;
            let fpm = parseInt(SimVar.GetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute"));
            let accel = SimVar.GetSimVarValue("ACCELERATION BODY Z", "feet per second squared") - SimVar.GetSimVarValue("FULL THROTTLE THRUST TO WEIGHT RATIO", "number") * 3;
            let fpmMax = Simplane.getAltitude() > 29000 ? 6000 - (Simplane.getAltitude() - 29000) : 6000;
            let fpmDelta = Utils.Clamp(((SimVar.GetSimVarValue("INCIDENCE ALPHA", "degrees") > 5 ? 5 - SimVar.GetSimVarValue("INCIDENCE ALPHA", "degrees") : 0) * 10 + accel * 20 - deltaSpeed * 5) * SimVar.GetSimVarValue("ANIMATION DELTA TIME", "seconds") * 30, -100, 100);
            if (deltaAltitude <= -500) {
            	fpmDelta = Utils.Clamp(fpm - 10 * SimVar.GetSimVarValue("ANIMATION DELTA TIME", "seconds") * 30, deltaAltitude < -1000 ? -9000 : deltaAltitude * 2, 9000);
            	SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", fpmDelta);
               this.SetVsVal(fpm);
            }
            else if (deltaAltitude >= 500) {
                SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", Utils.Clamp(fpm + fpmDelta, 1000, Math.min(fpmMax, deltaAltitude > 3000 ? 6000 : deltaAltitude * 2)));
                this.SetVsVal(fpm);
            }
            else {
                SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", this.apply_alt_delta_values(1000, 500));
            }
        }
        else {
            let deltaAltitude = parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") - Simplane.getAltitude());
            let deltaSpeed = this.getSuperCruiseSpeed() - Simplane.getMachSpeed();
            let fpm = parseInt(SimVar.GetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute"));
            let accel = SimVar.GetSimVarValue("ACCELERATION BODY Z", "feet per second squared") - fpm * 0.0005;
            let fpmMin = Simplane.getMachSpeed() < 1.7 ? 500 : (Simplane.getMachSpeed() > 1.75 ? (1.75 - Simplane.getMachSpeed()) * 5000 : 0);
            let fpmDelta = Utils.Clamp((accel * 20 - deltaSpeed * 1000 * (Simplane.getMachSpeed() > 1.7 ? 1 : 2)) * SimVar.GetSimVarValue("ANIMATION DELTA TIME", "seconds") * 30, -100, 100);
            if (deltaAltitude <= -500) {
            	fpmDelta = Utils.Clamp(fpm - 10 * SimVar.GetSimVarValue("ANIMATION DELTA TIME", "seconds") * 30, deltaAltitude < -1000 ? -9000 : deltaAltitude * 2, 9000);
            	SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", fpmDelta);
               this.SetVsVal(fpm);
            }
            else if (deltaAltitude >= 500) {
                SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", Utils.Clamp(fpm + fpmDelta, fpmMin, deltaAltitude > 3000 ? 6000 : deltaAltitude * 2));
                this.SetVsVal(fpm);
            }
            else {
                SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", this.apply_alt_delta_values(1000, 500));
            }
        }
    }
    apply_max_cruise_values() {
        if (Simplane.getMachSpeed() < 1.979 && this.getSuperCruiseSpeed() < 1.979) {
            this.set_AP_Vert_Mode(AP_Vert_Mode.MAX_CLIMB);
            this.apply_max_climb_values();
        }
        else {
            let deltaAltitude = parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") - Simplane.getAltitude());
            let deltaSpeed = (this.getSuperCruiseSpeed() < 2 ? this.getSuperCruiseSpeed() : 2) - Simplane.getMachSpeed();
            let fpm = parseInt(SimVar.GetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute"));
            let fpmDelta = Utils.Clamp((- deltaSpeed * 1000) * SimVar.GetSimVarValue("ANIMATION DELTA TIME", "seconds") * 30, -100, 100);
            //this.ap_long_value = deltaAltitude.toFixed(0) + " ft";
            if (deltaAltitude <= -500) {
            	fpmDelta = Utils.Clamp(fpm - 10 * SimVar.GetSimVarValue("ANIMATION DELTA TIME", "seconds") * 30, deltaAltitude < -1000 ? -9000 : deltaAltitude * 2, 6000);
            	SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", fpmDelta);
               this.SetVsVal(fpm);
            }
            else if (deltaAltitude >= 500 || deltaSpeed >= 0.02) {
                SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", Utils.Clamp(fpm + fpmDelta, -3000, deltaAltitude > 3000 ? 6000 : deltaAltitude * 2));
                this.SetVsVal(fpm);
            }
            else {
                SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", this.apply_alt_delta_values(1000, 500));
            }
        }
    }
    apply_pit_ias_hold_values() {
        let deltaAltitude = parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") - Simplane.getAltitude());
        let deltaSpeed = parseInt(SimVar.GetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots") - Simplane.getIndicatedSpeed());
        let fpm = parseInt(SimVar.GetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute"));
        let accel = (SimVar.GetSimVarValue("ACCELERATION BODY Z", "feet per second squared") - SimVar.GetSimVarValue("FULL THROTTLE THRUST TO WEIGHT RATIO", "number") * 3) * (35 - Math.abs(SimVar.GetSimVarValue("ATTITUDE INDICATOR BANK DEGREES", "degrees"))) / 35;
        let fpmDelta = Utils.Clamp(((SimVar.GetSimVarValue("INCIDENCE ALPHA", "degrees") > 5 ? 5 - SimVar.GetSimVarValue("INCIDENCE ALPHA", "degrees") : 0) * 10 + accel * 15 - deltaSpeed * 5) * SimVar.GetSimVarValue("ANIMATION DELTA TIME", "seconds") * 30, -100, 100);
        if (deltaAltitude >= 1000) {
            SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", Utils.Clamp(fpm + fpmDelta, 0, 15000));
            this.SetVsVal(fpm);
        }
        else if (deltaAltitude <= -1000) {
            SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", Utils.Clamp(fpm + fpmDelta, -20000, 0));
            this.SetVsVal(fpm);
        }
        else {
            SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", this.apply_alt_delta_values(2000, 1000));
       }
    }
    apply_pit_mach_hold_values() {
        let deltaAltitude = parseInt(SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") - Simplane.getAltitude());
        let deltaSpeed = SimVar.GetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach") - Simplane.getMachSpeed();
        let fpm = parseInt(SimVar.GetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute"));
        let accel = SimVar.GetSimVarValue("ACCELERATION BODY Z", "feet per second squared") + fpm * 0.00012;
        let fpmDelta = Utils.Clamp((accel * 20 - deltaSpeed * 2000) * SimVar.GetSimVarValue("ANIMATION DELTA TIME", "seconds") * 30, -1000, 1000);
        // if (deltaAltitude >= 500 || deltaAltitude <= -500) {
        //     SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", Utils.Clamp(fpm + fpmDelta, deltaAltitude > 0 ? -1000 : -20000, 15000));
        //     this.SetVsVal(fpm);
        // }
        // else {
        //     SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", this.apply_alt_delta_values(1000, 500));
        // }
        if (deltaAltitude >= 1000) {
            SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", Utils.Clamp(fpm + fpmDelta, 0, 15000));
            this.SetVsVal(fpm);
        }
        else if (deltaAltitude <= -1000) {
            SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", Utils.Clamp(fpm + fpmDelta, -20000, 0));
            this.SetVsVal(fpm);
        }
        else {
            SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", this.apply_alt_delta_values(2000, 1000));
       }
    }
    apply_ralt_delta_values(val, deltatarget, target) {
        let delta = target - Simplane.getAltitudeAboveGround();
        if (delta >= 0 && delta < deltatarget) {
            let fpm = this.getInterpolatedVsSpeed(0, deltatarget, 0, val, delta)
            this.SetVsVal(fpm);
        }
        else if (delta >= deltatarget) {
            this.SetVsVal(val);
        }
        else if (delta < 0 && delta > -deltatarget) {
            let fpm = this.getInterpolatedVsSpeed(0, -deltatarget, 0, -val, delta)
            this.SetVsVal(fpm);
        }
        else if (delta <= -deltatarget) {
            this.SetVsVal(-val);
        }
    }
    flare_constant(fpmmin){
        if (Simplane.getVerticalSpeed()>fpmmin-fpmmin/4){
            this._StopFlare=true;
        }
        if(this._StopFlare){
            this.SetVsVal(-3000);
        }
        else{
            let fpm = parseInt(Utils.Clamp(parseInt(Simplane.getVerticalSpeed())-(parseInt(Simplane.getVerticalSpeed())-fpmmin)/1.5, -1000, fpmmin));
            this.SetVsVal(fpm);
        }
    }
    getInterpolatedVsSpeed(minAlt, maxAlt, minVs, maxVs, altitude) {
        let Vspeed = minVs + ((altitude - minAlt) / (maxAlt - minAlt)) * (maxVs - minVs);
        return Vspeed;
    }
    setRAltOn() {
        if (!SimVar.GetSimVarValue("AUTOPILOT ALT RADIO MODE", "Bool")) {
            SimVar.SetSimVarValue("K:AP_ALT_RADIO_MODE_ON", "number", 0);
        }
    }
    setRAltOff() {
        if (SimVar.GetSimVarValue("AUTOPILOT ALT RADIO MODE", "Bool")) {
            SimVar.SetSimVarValue("K:AP_ALT_RADIO_MODE_OFF", "number", 0);
        }
    }
    setAltOn() {
        if (!Simplane.getAutoPilotAltitudeLockActive()) {
            SimVar.SetSimVarValue("K:AP_ALT_HOLD_ON", "number", 0);
        }
    }
    setAltOff() {
        if (Simplane.getAutoPilotAltitudeLockActive()) {
            SimVar.SetSimVarValue("K:AP_ALT_VAR_SET_ENGLISH", "feet", 0);
            SimVar.SetSimVarValue("K:AP_ALT_HOLD_OFF", "number", 0);
        }
    }
    setVsOn() {
        if (!Simplane.getAutoPilotVerticalSpeedHoldActive()) {
            SimVar.SetSimVarValue("K:AP_PANEL_VS_ON", "number", 0);
        }
    }
    setVsOff() {
        if (Simplane.getAutoPilotVerticalSpeedHoldActive()) {
            SimVar.SetSimVarValue("K:AP_PANEL_VS_OFF", "number", 0);
        }
    }
    setPitOn() {
        if (!Simplane.getAutoPilotVerticalSpeedHoldActive()) {
            SimVar.SetSimVarValue("AP_PITCH_LEVELER_ON", "number", 0);
        }
    }
    setPitOff() {
        if (!Simplane.getAutoPilotVerticalSpeedHoldActive()) {
            SimVar.SetSimVarValue("AP_PITCH_LEVELER_OFF", "number", 0);
        }
    }
    setMachOn() {
        if (!Simplane.getAutoPilotMachHold()) {
            Simplane.setAutoPilotMachModeActive(1);
            SimVar.SetSimVarValue("K:AP_MACH_ON", "number", 0);
        }
        this._iasHold = false;
    }
    setMachOff() {
        if (Simplane.getAutoPilotMachHold()) {
            Simplane.setAutoPilotMachModeActive(0);
            SimVar.SetSimVarValue("K:AP_MACH_OFF", "number", 0);
        }
        this._MachHold = false;
        this._iasHold = false;
    }
    setIasOn() {
        if (!Simplane.getAutoPilotAirspeedHold()) {
            Simplane.setAutoPilotMachModeActive(0);
            SimVar.SetSimVarValue("K:AP_AIRSPEED_ON", "number", 0);
        }
        this._MachHold = false;
    }
    setIasOff() {
        if (Simplane.getAutoPilotAirspeedHold()) {
            Simplane.setAutoPilotMachModeActive(0);
            SimVar.SetSimVarValue("K:AP_AIRSPEED_OFF", "number", 0);
        }
        this._MachHold = false;
        this._iasHold = false;
    }
    setRPMOn() {
        if (!SimVar.GetSimVarValue("AUTOPILOT RPM HOLD", "Bool")) {
            Simplane.setAutoPilotMachModeActive(0);
            SimVar.SetSimVarValue("K:AP_N1_HOLD", "number", 0);
        }
        this._MachHold = false;
    }
    setRPMOff() {
        if (SimVar.GetSimVarValue("AUTOPILOT RPM HOLD", "Bool")) {
            Simplane.setAutoPilotMachModeActive(0);
            SimVar.SetSimVarValue("K:AP_N1_HOLD", "number", 0);
        }
        this._MachHold = false;
    }
    setBankOn() {
        if (!SimVar.GetSimVarValue("AUTOPILOT WING LEVELER", "Bool")) {
            SimVar.SetSimVarValue("K:AP_WING_LEVELER_ON", "number", 0);
        }
    }
    setBankOff() {
        if (SimVar.GetSimVarValue("AUTOPILOT WING LEVELER", "Bool")) {
            SimVar.SetSimVarValue("K:AP_WING_LEVELER_OFF", "number", 0);
        }
    }
    setNavOn() {
        this.setHdgOff();
        if (!SimVar.GetSimVarValue("AUTOPILOT NAV1 LOCK", "Bool")) {
            SimVar.SetSimVarValue("K:AP_NAV1_HOLD_ON", "number", 0);
        }
    }
    setNavOff() {
        if (SimVar.GetSimVarValue("AUTOPILOT NAV1 LOCK", "Bool")) {
            SimVar.SetSimVarValue("K:AP_NAV1_HOLD_OFF", "number", 0);
        }
    }
    setHdgOn() {
        this.setNavOff();
        if (!SimVar.GetSimVarValue("AUTOPILOT HEADING LOCK", "Bool")) {
            SimVar.SetSimVarValue("K:AP_HDG_HOLD_ON", "number", 0);
        }
    }
    setHdgOff() {
        if (SimVar.GetSimVarValue("AUTOPILOT HEADING LOCK", "Bool")) {
            SimVar.SetSimVarValue("K:AP_HDG_HOLD_OFF", "number", 0);
        }
    }
    setAppOn() {
        if (!SimVar.GetSimVarValue("AUTOPILOT NAV1 LOCK", "Bool") && !SimVar.GetSimVarValue("AUTOPILOT APPROACH HOLD", "Bool")) {
            this.setNavOn();
        }
        if (SimVar.GetSimVarValue("AUTOPILOT NAV1 LOCK", "Bool") && !SimVar.GetSimVarValue("AUTOPILOT APPROACH HOLD", "Bool")) {
            SimVar.SetSimVarValue("K:AP_APR_HOLD_ON", "number", 0);
        }
    }
    setAppOff() {
        if (SimVar.GetSimVarValue("AUTOPILOT APPROACH HOLD", "Bool")) {
            SimVar.SetSimVarValue("K:AP_APR_HOLD_OFF", "number", 0)
        }
    }
    set_AP_Long_Off() {
        Simplane.setAutoPilotMachModeActive(0);
        this.setIasOff();
        this.setMachOff();
    }
    set_AP_Vert_Off() {
        this.setVsOff();
        this.setAltOff();
    }
    set_AP_Lat_Off() {
        this.setAppOff();
        this.setNavOff();
        this.setHdgOff();
    }
    SetVsVal(val) {
        SimVar.SetSimVarValue("K:AP_VS_VAR_SET_ENGLISH", "feet per minute", parseInt(val));
    }
    SetIasVal(val) {
        SimVar.SetSimVarValue("K:AP_SPD_VAR_SET", "knots", parseInt(val));
    }
    SetMachVal(val) {
        SimVar.SetSimVarValue("K:AP_MACH_VAR_SET", "mach", val * 100);
    }
    SetAltVal(val) {
        SimVar.SetSimVarValue("K:AP_ALT_VAR_SET_ENGLISH", "feet", val);
    }
    SetApHdgVal(val) {
        SimVar.SetSimVarValue("AUTOPILOT HEADING LOCK DIR", "degrees", val);
    }
    heading_inc(val) {
        SimVar.SetSimVarValue("L:HDG_AP_VALUE", "degree", SimVar.GetSimVarValue("L:HDG_AP_VALUE", "degrees") + parseInt(val))
    }
    heading_dec(val) {
        SimVar.SetSimVarValue("L:HDG_AP_VALUE", "degree", SimVar.GetSimVarValue("L:HDG_AP_VALUE", "degrees") - parseInt(val))
    }
    checkBugValues() {
        if (SimVar.GetSimVarValue("L:HDG_AP_VALUE", "degrees") > 359) { SimVar.SetSimVarValue("L:HDG_AP_VALUE", "degrees", 0) }
        if (SimVar.GetSimVarValue("L:HDG_AP_VALUE", "degrees") < 0) { SimVar.SetSimVarValue("L:HDG_AP_VALUE", "degrees", 359) }
        if (SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") > 99000) { SimVar.SetSimVarValue("L:ALT_AP_VALUE", "feet", 99000) }
        if (SimVar.GetSimVarValue("L:ALT_AP_VALUE", "feet") < 0) { SimVar.SetSimVarValue("L:ALT_AP_VALUE", "feet", 0) }
        if (SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots") > 640) { SimVar.SetSimVarValue("L:IAS_AP_VALUE", "knots", 640) }
        if (SimVar.GetSimVarValue("L:IAS_AP_VALUE", "knots") < 0) { SimVar.SetSimVarValue("L:IAS_AP_VALUE", "knots", 0) }
        if (SimVar.GetSimVarValue("L:MACH_AP_VALUE", "mach") > 12.04) { SimVar.SetSimVarValue("L:MACH_AP_VALUE", "mach", 12.04) }
        if (SimVar.GetSimVarValue("L:MACH_AP_VALUE", "mach") < 0.3) { SimVar.SetSimVarValue("L:MACH_AP_VALUE", "mach", 0.3) }
        if (SimVar.GetSimVarValue("L:AP_IAS_VAL", "knots") > 640) { SimVar.SetSimVarValue("L:AP_IAS_VAL", "knots", 640) }
        if (SimVar.GetSimVarValue("L:AP_IAS_VAL", "knots") < 130) { SimVar.SetSimVarValue("L:AP_IAS_VAL", "knots", 130) }
        if (SimVar.GetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach") > 12.04) { SimVar.SetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach", 12.04) }
        if (SimVar.GetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach") < 0.3) { SimVar.SetSimVarValue("L:AP_PIT_MACH_HOLD_SEL_VAL", "mach", 0.3) }
        if (SimVar.GetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots") > 640) { SimVar.SetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots", 640) }
        if (SimVar.GetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots") < 130) { SimVar.SetSimVarValue("L:AP_PIT_IAS_HOLD_SEL_VAL", "knots", 130) }
        if (SimVar.GetSimVarValue("L:AP_MACH_VALUE", "mach") > 12.04) { SimVar.SetSimVarValue("L:AP_MACH_VALUE", "mach", 12.04) }
        if (SimVar.GetSimVarValue("L:AP_MACH_VALUE", "mach") < 0.3) { SimVar.SetSimVarValue("L:AP_MACH_VALUE", "mach", 0.3) }
        if (SimVar.GetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute") < -6000) { SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", -6000) }
        if (SimVar.GetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute") > 6000) { SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", 6000) }
        if (SimVar.GetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute") < -6000) { SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", -6000) }
        if (SimVar.GetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute") > 6000) { SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", 6000) }
    }
    check_ap_transitions() {
        if (this.AP_Vert_Mode !== AP_Vert_Mode.MAX_CRUISE && this.AP_Long_Mode === AP_Long_Mode.MAX_CRUISE) {
            this.set_AP_Long_Mode(AP_Long_Mode.NONE);
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.MAX_CLIMB && this.AP_Long_Mode === AP_Long_Mode.MAX_CLIMB) {
            this.set_AP_Long_Mode(AP_Long_Mode.NONE);
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.PIT_IAS_HOLD && this.AP_Long_Mode === AP_Long_Mode.PIT_IAS_HOLD) {
            this.set_AP_Long_Mode(AP_Long_Mode.NONE);
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.PIT_MACH_HOLD && this.AP_Long_Mode === AP_Long_Mode.PIT_MACH_HOLD) {
            this.set_AP_Long_Mode(AP_Long_Mode.NONE);
        }
        if (this.AP_Lat_Mode !== AP_Lat_Mode.NAV_GLIDE) {
            if (this.AP_Vert_Mode === AP_Vert_Mode.GLIDE_HOLD) { this.set_AP_Vert_Mode(AP_Vert_Mode.NONE); }
        }
        if (this.AP_Lat_Mode !== AP_Lat_Mode.NAV_LAND) {
            if (this.AP_Vert_Mode === AP_Vert_Mode.LAND_HOLD) { this.set_AP_Vert_Mode(AP_Vert_Mode.NONE); }
            if (this.AP_Long_Mode === AP_Long_Mode.LAND) { this.set_AP_Long_Mode(AP_Long_Mode.NONE); }
            if (this.AP_Long_Mode === AP_Long_Mode.IDLE) { this.set_AP_Long_Mode(AP_Long_Mode.NONE); }
        }
        if (this.AP_Lat_Mode !== AP_Lat_Mode.TO_GA) {
            if (this.AP_Vert_Mode === AP_Vert_Mode.TO_GA) { this.set_AP_Vert_Mode(AP_Vert_Mode.NONE); }
            if (this.AP_Long_Mode === AP_Long_Mode.TO_GA) { this.set_AP_Long_Mode(AP_Long_Mode.NONE); }
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.ALT_HOLD) {
            this._altHold = false;
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.VS_HOLD) {
            this._vsHold = false;
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.PIT_HOLD) {
            this._pitHold = false;
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.LAND_HOLD) {
            this._StopFlare = false;
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.FLARE) {
            if (this.AP_Long_Mode === AP_Long_Mode.IDLE) { this.set_AP_Long_Mode(AP_Long_Mode.NONE); }
            this._StopFlare = false;
        }
        if (this.AP_Lat_Mode !== AP_Lat_Mode.HDG) {
            this._hdgHold = false;
        }
        if (this.AP_Long_Mode !== AP_Long_Mode.IASHOLD) {
            this._iasHold = false;
        }
        if (this.AP_Long_Mode !== AP_Long_Mode.MACHHOLD) {
            this._MachHold = false;
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.PIT_IAS_HOLD && this.AP_Vert_Mode !== AP_Vert_Mode.ALT_ACQ) {
            this._pitiasHold = false;
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.PIT_MACH_HOLD) {
            this._pitMachHold = false;
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.PIT_IAS_HOLD && this.AP_Vert_Mode !== AP_Vert_Mode.PIT_MACH_HOLD && this.AP_Vert_Mode !== AP_Vert_Mode.ALT_ACQ) {
            SimVar.SetSimVarValue("L:AP_PIT_HOLD_FPM", "feet per minute", parseInt(Simplane.getVerticalSpeed()));
        }
        if (this.AP_Vert_Mode !== AP_Vert_Mode.MAX_CLIMB && this.AP_Vert_Mode !== AP_Vert_Mode.MAX_CRUISE) {
            SimVar.SetSimVarValue("L:AP_MAXCLB_FPM", "feet per minute", parseInt(Simplane.getVerticalSpeed()));
        }
    }
    getMaxCruiseSpeed() {
        let minAlt = 0;
        let maxAlt = 60000;
        let minSp = 0.6;
        let maxSp = 2.04;
        let altitude = Simplane.getAltitude();
        let atrAct = Simplane.getAutoPilotThrottleArmed(0);
        let speed = 1.0;
        if (atrAct) {
            if (altitude >= 10000 && altitude <= 60000) {
                speed = minSp + ((altitude - minAlt) / (maxAlt - minAlt)) * (maxSp - minSp);
                return speed;
            }
            else { return 1.0; }
        }
    }
    setMaxCruiseSpeed() {
        let speed = this.getMaxCruiseSpeed();
        Simplane.setAutoPilotMachModeActive(1);
        if (Simplane.getAutoPilotMachModeActive()) {
            SimVar.SetSimVarValue("K:AP_MACH_VAR_SET", "mach", speed * 100);
        }
    }
    getFlapTakeOffSpeed() {
        return 250;
    }
    getSlatTakeOffSpeed() {
        let dWeight = (this.getWeight() - 47) / (78 - 47);
        return 250;
    }
    getClbManagedSpeed() {
        let maxSpeed = 540;
        if (isFinite(this.v2Speed)) {
            let altitude = Simplane.getAltitude();
            if (altitude < this.thrustReductionAltitude) {
                maxSpeed = this.v2Speed + 10;
            }
        }
        let dCI = this.getCostIndexFactor();
        dCI = dCI * dCI;
        let speed = 400 * (1 - dCI) + 540 * dCI;
        if (this.overSpeedLimitThreshold) {
            if (Simplane.getAltitude() < 9800) {
                speed = Math.min(speed, 400);
                this.overSpeedLimitThreshold = false;
            }
        }
        else if (!this.overSpeedLimitThreshold) {
            if (Simplane.getAltitude() < 10000) {
                speed = Math.min(speed, 320);
            }
            else if (Simplane.getAltitude() < 37000) {
                speed = Math.min(speed, 400);
            }
            else if (Simplane.getAltitude() < 62000) {
                speed = Math.min(speed, 540);
            }
            else {
                this.overSpeedLimitThreshold = true;
            }
        }
        return Math.min(maxSpeed, speed);
    }
    getMaxCrzSpeed() {
        let dCI = this.getCostIndexFactor();
        dCI = dCI * dCI;
        if (Simplane.getAltitude() < 1500) {
            return 250;
        }
        else if (Simplane.getAltitude() < 5000) {
            return 320;
        }
        else if (Simplane.getAltitude() < 34000) {
            return 400;
        }
        else if (Simplane.getAltitude() < 40000) {
            let IntSpd = 1.16 + ((((Simplane.getAltitude() / 1000) - 34) / 6) * 0.34)
            return Simplane.getMachToKias(IntSpd);
        }
        else if (Simplane.getAltitude() < 52000) {
            let IntSpd = 1.5 + ((((Simplane.getAltitude() / 1000) - 40) / 10) * 0.5)
            return Simplane.getMachToKias(IntSpd);
        }
        else if (Simplane.getAltitude() < 62000) {
            if (Simplane.getTotalAirTemperature() >= 129) {
                return Simplane.getMachToKias(2.00);
            }
            else {
                if (Simplane.getTotalAirTemperature() < 127) {
                    return Simplane.getMachToKias(2.04);
                }
                else {
                    return Simplane.getMachToKias(2.02);
                }
            }
        }
    }
    onEvent(_event) {
        super.onEvent(_event);
        console.log("A320_Neo_CDU_MainDisplay onEvent " + _event);
        if (_event === "MAX_CLIMB") {
            this.toggleMaxClimb();
        }
        if (_event === "MAX_CRUISE") {
            this.toggleMaxCruise();
        }
        if (_event === "ALT_HOLD") {
            this.toggleAltHold();
        }
        if (_event === "IAS_HOLD") {
            this.toggleIasHold();
        }
        if (_event === "MACH_HOLD") {
            this.toggleMachHold();
        }
        if (_event === "PIT_IAS_HOLD") {
            this.togglePitIasHold();
        }
        if (_event === "PIT_MACH_HOLD") {
            this.togglePitMachHold();
        }
        if (_event === "ALT_ACQ") {
            this.toggleAltAcqHold();
        }
        if (_event === "IAS_ACQ") {
            this.toggleIasAcqHold();
        }
        if (_event === "HDGTRK_HOLD") {
            this.toggleHdgTrkHold();
        }
        if (_event === "HDG_HOLD") {
            this.toggleHdgHold();
        }
        if (_event === "PIT_HOLD") {
            this.togglePitHold();
        }
        if (_event === "VS_HOLD") {
            this.toggleVsHold();
        }
        if (_event === "VORLOC_HOLD") {
            this.toggleVorLocHold();
        }
        if (_event === "LAND_HOLD") {
            this.toggleLandHold();
        }
        if (_event === "GLIDE_HOLD") {
            this.toggleGlideHold();
        }
        if (_event === "INS_HOLD") {
            this.toggleInsHold();
        }
        if (_event === "BC_HOLD") {
            this.toggleBcHold();
        }
        if (_event === "TURB_HOLD") {
            this.toggleTurbHold();
        }
        if (_event === "TOGA_HOLD") {
            this.toggleTogaHold();
        }
    }
    toggleMaxClimb() {
        this.set_AP_Vert_Mode(this.AP_Vert_Mode !== AP_Vert_Mode.MAX_CLIMB ? AP_Vert_Mode.MAX_CLIMB : AP_Vert_Mode.PIT_HOLD)
    }
    toggleMaxCruise() {
        this.set_AP_Vert_Mode(this.AP_Vert_Mode !== AP_Vert_Mode.MAX_CRUISE ? AP_Vert_Mode.MAX_CRUISE : AP_Vert_Mode.PIT_HOLD)
    }
    togglePitHold() {
        this.set_AP_Vert_Mode(this.AP_Vert_Mode !== AP_Vert_Mode.PIT_HOLD ? AP_Vert_Mode.PIT_HOLD : AP_Vert_Mode.NONE)
    }
    toggleAltHold() {
        this.set_AP_Vert_Mode(this.AP_Vert_Mode !== AP_Vert_Mode.ALT_HOLD ? AP_Vert_Mode.ALT_HOLD : AP_Vert_Mode.PIT_HOLD)
    }
    toggleVsHold() {
        this.set_AP_Vert_Mode(this.AP_Vert_Mode !== AP_Vert_Mode.VS_HOLD ? AP_Vert_Mode.VS_HOLD : AP_Vert_Mode.PIT_HOLD)
    }
    togglePitIasHold() {
        this.set_AP_Vert_Mode(this.AP_Vert_Mode !== AP_Vert_Mode.PIT_IAS_HOLD ? AP_Vert_Mode.PIT_IAS_HOLD : AP_Vert_Mode.PIT_HOLD)
    }
    togglePitMachHold() {
        this.set_AP_Vert_Mode(this.AP_Vert_Mode !== AP_Vert_Mode.PIT_MACH_HOLD ? AP_Vert_Mode.PIT_MACH_HOLD : AP_Vert_Mode.PIT_HOLD)
    }
    toggleAltAcqHold() {
        this.set_AP_Vert_Mode(this.AP_Vert_Mode !== AP_Vert_Mode.ALT_ACQ ? AP_Vert_Mode.ALT_ACQ : AP_Vert_Mode.PIT_HOLD)
    }
    toggleIasHold() {
        this.set_AP_Long_Mode(this.AP_Long_Mode !== AP_Long_Mode.IASHOLD ? AP_Long_Mode.IASHOLD : AP_Long_Mode.NONE)
    }
    toggleMachHold() {
        this.set_AP_Long_Mode(this.AP_Long_Mode !== AP_Long_Mode.MACHHOLD ? AP_Long_Mode.MACHHOLD : AP_Long_Mode.NONE)
    }
    toggleIasAcqHold() {
        this.set_AP_Long_Mode(this.AP_Long_Mode !== AP_Long_Mode.IASACQ ? AP_Long_Mode.IASACQ : AP_Long_Mode.IASHOLD)
    }
    toggleHdgTrkHold() {
        this.set_AP_Lat_Mode(this.AP_Lat_Mode !== AP_Lat_Mode.HTRK ? AP_Lat_Mode.HTRK : AP_Lat_Mode.ROLL)
    }
    toggleHdgHold() {
        this.set_AP_Lat_Mode(this.AP_Lat_Mode !== AP_Lat_Mode.HDG ? AP_Lat_Mode.HDG : AP_Lat_Mode.ROLL)
    }
    toggleVorLocHold() {
        this.set_AP_Lat_Mode(this.AP_Lat_Mode !== AP_Lat_Mode.NAV_VOR ? AP_Lat_Mode.NAV_VOR : AP_Lat_Mode.ROLL)
    }
    toggleInsHold() {
        this.set_AP_Lat_Mode(this.AP_Lat_Mode !== AP_Lat_Mode.NAV_INS ? AP_Lat_Mode.NAV_INS : AP_Lat_Mode.ROLL)
    }
    toggleLandHold() {
        this.set_AP_Lat_Mode(this.AP_Lat_Mode !== AP_Lat_Mode.NAV_LAND ? AP_Lat_Mode.NAV_LAND : AP_Lat_Mode.ROLL)
    }
    toggleGlideHold() {
        this.set_AP_Lat_Mode(this.AP_Lat_Mode !== AP_Lat_Mode.NAV_GLIDE ? AP_Lat_Mode.NAV_GLIDE : AP_Lat_Mode.ROLL)
    }
    toggleTogaHold() {
        this.set_AP_Lat_Mode(this.AP_Lat_Mode !== AP_Lat_Mode.TO_GA ? AP_Lat_Mode.TO_GA : AP_Lat_Mode.ROLL)
    }
    toggleBcHold() {
        SimVar.SetSimVarValue("K:AP_BC_HOLD", "number", 0);
    }
    toggleTurbHold() {
        SimVar.SetSimVarValue("K:YAW_DAMPER_TOGGLE", "number", 0);
    }
    getInterpolatedSpeed(minAlt, maxAlt, minSp, maxSp, altitude) {
        let speed = minSp + ((altitude - minAlt) / (maxAlt - minAlt)) * (maxSp - minSp);
        return speed;
    }
    getInterpolatedVsSpeed(minAlt, maxAlt, minVs, maxVs, altitude) {
        let Vspeed = minVs + ((altitude - minAlt) / (maxAlt - minAlt)) * (maxVs - minVs);
        return Vspeed;
    }
    getMaxClimbSpeed() {
        let altitude = Simplane.getAltitude();
        if (altitude <= 5000) {
            return this.getInterpolatedSpeed(0, 5000, 320, 400, altitude);
        }
        if (altitude >= 5000 && altitude < 32000) {
            return 400;
        }
        if (altitude > 32000 && altitude <= 48000) {
            return this.getInterpolatedSpeed(32000, 48000, 400, 640, altitude);
        }
        if (altitude > 48000 && altitude <= 60000) {
            return this.getInterpolatedSpeed(48000, 60000, 640, 540, altitude);
        }
        if (altitude > 60000) {
            return 540
        }
    }
    getSuperCruiseSpeed() {
        let altitude = Simplane.getAltitude();
        if (altitude <= 5000) {
            return this.getInterpolatedSpeed(0, 5000, 0.5, 0.66, altitude);
        }
        if (altitude >= 5000 && altitude < 32000) {
            return this.getInterpolatedSpeed(5000, 32000, 0.66, 1.08, altitude);
        }
        if (altitude > 32000 && altitude <= 42000) {
            return this.getInterpolatedSpeed(32000, 42000, 1.04, 1.56, altitude);
        }
        if (altitude > 42000 && altitude <= 50000) {
            return this.getInterpolatedSpeed(42000, 50000, 1.56, 1.98, altitude);
        }
        if (altitude > 50000 && altitude <= 60000) {
            return this.getInterpolatedSpeed(50000, 60000, 1.98, 2.04, altitude);
        }
        if (altitude > 60000) {
            return 2.04
        }
    }
    check_SRS() {
        if(
        SimVar.GetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:1", "percent") > 89 || 
        SimVar.GetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:2", "percent") > 89 ||
        SimVar.GetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:3", "percent") > 89 ||
        SimVar.GetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:4", "percent") > 89
        ) {
            if(SimVar.GetSimVarValue("SIM ON GROUND", "Bool") && this.AP_Vert_Mode !== AP_Vert_Mode.SRS) {
                this.set_AP_Vert_Mode(AP_Vert_Mode.SRS);
            }
        }
    }
	check_glideAPdisc(){
		if(this.AP_Lat_Mode === AP_Lat_Mode.NAV_GLIDE && Simplane.getAltitudeAboveGround() < 85){
            this.set_AP_Lat_Mode(AP_Lat_Mode.NONE);
            this.set_AP_Long_Mode(AP_Long_Mode.NONE);
            SimVar.SetSimVarValue("K:AUTO_THROTTLE_ARM", "number", 0);  
            SimVar.SetSimVarValue("K:AUTOPILOT_OFF", "number", 0);
		}
    }
    check_autoland() {
        this.check_retard();
        this.check_rollout();
        this.check_flare();
	}
    check_flare() {
        if (this.AP_Vert_Mode === AP_Vert_Mode.LAND_HOLD) {
            let FlareAlt=95*parseInt(-Simplane.getVerticalSpeed())/(1000*parseFloat(SimVar.GetSimVarValue("G FORCE", "GFORCE"))^2.5);
            if(Simplane.getAltitudeAboveGround() < FlareAlt) {
                this.set_AP_Vert_Mode(AP_Vert_Mode.FLARE);
            }
        }
    }
    check_retard() {
        if(this.AP_Lat_Mode === AP_Lat_Mode.NAV_LAND) {
            if(Simplane.getAltitudeAboveGround() < 45) {
                this.set_AP_Long_Mode(AP_Long_Mode.IDLE);
            }
        }
    }
    check_rollout() {
        if(this.AP_Lat_Mode === AP_Lat_Mode.NAV_LAND) {
            if(SimVar.GetSimVarValue("SIM ON GROUND", "bool")) {
                SimVar.SetSimVarValue("K:AUTOPILOT_OFF", "number", 0);
			    this.set_AP_Lat_Mode(AP_Lat_Mode.NONE);
                this.set_AP_Vert_Mode(AP_Vert_Mode.NONE);
                this.set_AP_Long_Mode(AP_Long_Mode.NONE);
                SimVar.SetSimVarValue("ELEVATOR TRIM POSITION", "degrees", parseFloat(-SimVar.GetSimVarValue("INCIDENCE ALPHA", "degrees")));
            }
        }
    }
    checkInFlightReverse(){
        if (SimVar.GetSimVarValue("L:FLIGHT_REV_ARM", "Bool")){
            if (SimVar.GetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:1", "percent") <=0){
                SimVar.SetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:1", "percent", -SimVar.GetSimVarValue("BRAKE LEFT POSITION EX1", "position")*25);
            }
            if (SimVar.GetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:2", "percent") <=0){
                SimVar.SetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:2", "percent", -SimVar.GetSimVarValue("BRAKE LEFT POSITION EX1", "position")*25);
            }
            if (SimVar.GetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:3", "percent") <=0){
                SimVar.SetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:3", "percent", -SimVar.GetSimVarValue("BRAKE RIGHT POSITION EX1", "position")*25);
            }
            if (SimVar.GetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:4", "percent") <=0){
                SimVar.SetSimVarValue("GENERAL ENG THROTTLE LEVER POSITION:4", "percent", -SimVar.GetSimVarValue("BRAKE RIGHT POSITION EX1", "position")*25);
            }
        }
    }
    checkMWSWarnings(){
        this.MWSTrim();
        this.MWSStab();
        this.MWSADS();
        this.MWSFeel();
        this.MWSEng1A();
        this.MWSEng2A();
        this.MWSEng3A();
        this.MWSEng4A();
        this.MWSEng1B();
        this.MWSEng2B();
        this.MWSEng3B();
        this.MWSEng4B();
        this.MWSElec1();
        this.MWSFuel();
        this.MWSThrot();
        this.MWSThrottle();
        this.MWSPress();
        this.MWSInt1A();
        this.MWSInt2A();
        this.MWSInt3A();
        this.MWSInt4A();
        this.MWS_M_CG();
    }
    triggerMWSWarning(){
        if(SimVar.GetSimVarValue("L:sound_aural_warning_single_stroke_gong", "bool")==0){
            if(SimVar.GetSimVarValue("L:MWS_INHIBIT", "Bool") == 0) {
                SimVar.SetSimVarValue("L:sound_aural_warning_single_stroke_gong", "bool", 1);
                SimVar.SetSimVarValue("L:sound_aural_warning_single_stroke_gong_off", "bool", 0);
            }
        }
        else{
            if(SimVar.GetSimVarValue("L:MWS_INHIBIT", "Bool") == 0) {
                SimVar.SetSimVarValue("L:sound_aural_warning_single_stroke_gong", "bool", 0);
                SimVar.SetSimVarValue("L:sound_aural_warning_single_stroke_gong_off", "bool", 1);
            }
        }
    }
    MWSTrim(){
        if (SimVar.GetSimVarValue("L:ELEC_TRIM_FAILB", "Bool")==0 && SimVar.GetSimVarValue("L:ELEC_TRIM_FAIL", "Bool")==0) {
            if(this._LightTrim==false){
                this.triggerMWSWarning();
            }
            this._LightTrim = true;
        }
        else{
            if(this._LightTrim==true){
                this.triggerMWSWarning();
            }
            this._LightTrim = false;
        }
    }
    MWSStab(){
        if (!SimVar.GetSimVarValue("L:AUTO_STAB_PITCH", "Bool") && !SimVar.GetSimVarValue("L:AUTO_STAB_PITCH2", "Bool") || !SimVar.GetSimVarValue("L:AUTO_STAB_ROLL", "Bool") && !SimVar.GetSimVarValue("L:AUTO_STAB_ROLL2", "Bool") || !SimVar.GetSimVarValue("L:AUTO_STAB_YAW", "Bool") && !SimVar.GetSimVarValue("L:AUTO_STAB_YAW2", "Bool")) {
            if(this._LightStab==false){
                this.triggerMWSWarning();
            }
            this._LightStab = true;
        }
        else{
            if(this._LightStab==true){
                this.triggerMWSWarning();
            }
            this._LightStab = false;
        }
    }
    MWSADS(){
        if (SimVar.GetSimVarValue("L:ADS_1", "Number")==1 && SimVar.GetSimVarValue("L:ADS_2", "Number")==1) {
            if(this._LightADS==false){
                this.triggerMWSWarning();
            }
            this._LightADS = true;
        }
        else{
            if(this._LightADS==true){
                this.triggerMWSWarning();
            }
            this._LightADS = false;
        }
    }
    MWSFeel(){
        if (!SimVar.GetSimVarValue("L:AUTO_Feel_PITCH", "Bool") && !SimVar.GetSimVarValue("L:AUTO_Feel_PITCH2", "Bool") || !SimVar.GetSimVarValue("L:AUTO_Feel_ROLL", "Bool") && !SimVar.GetSimVarValue("L:AUTO_Feel_ROLL2", "Bool") || !SimVar.GetSimVarValue("L:AUTO_Feel_YAW", "Bool") && !SimVar.GetSimVarValue("L:AUTO_Feel_YAW2", "Bool")) {
            if(this._LightFeel==false){
                this.triggerMWSWarning();
            }
            this._LightFeel = true;
        }
        else{
            if(this._LightFeel==true){
                this.triggerMWSWarning();
            }
            this._LightFeel = false;
        }
    }
    MWSEng1A(){
        if (SimVar.GetSimVarValue("L:SHOT_1", "Bool")) {
            if(this._LightEng1A==false){
                this.triggerMWSWarning();
            }
            this._LightEng1A = true;
        }
        else{
            if(this._LightEng1A==true){
                this.triggerMWSWarning();
            }
            this._LightEng1A = false;
        }
    }
    MWSEng2A(){
        if (SimVar.GetSimVarValue("L:SHOT_2", "Bool")) {
            if(this._LightEng2A==false){
                this.triggerMWSWarning();
            }
            this._LightEng2A = true;
        }
        else{
            if(this._LightEng2A==true){
                this.triggerMWSWarning();
            }
            this._LightEng2A = false;
        }
    }
    MWSEng3A(){
        if (SimVar.GetSimVarValue("L:SHOT_3", "Bool")) {
            if(this._LightEng3A==false){
                this.triggerMWSWarning();
            }
            this._LightEng3A = true;
        }
        else{
            if(this._LightEng3A==true){
                this.triggerMWSWarning();
            }
            this._LightEng3A = false;
        }
    }
    MWSEng4A(){
        if (SimVar.GetSimVarValue("L:SHOT_4", "Bool")) {
            if(this._LightEng4A==false){
                this.triggerMWSWarning();
            }
            this._LightEng4A = true;
        }
        else{
            if(this._LightEng4A==true){
                this.triggerMWSWarning();
            }
            this._LightEng4A = false;
        }
    }
    MWSEng1B(){
        if (SimVar.GetSimVarValue("A:ENG N2 RPM:1", "percent")<10) {
            if(this._LightEng1B==false){
                this.triggerMWSWarning();
            }
            this._LightEng1B = true;
        }
        else{
            if(this._LightEng1B==true){
                this.triggerMWSWarning();
            }
            this._LightEng1B = false;
        }
    }
    MWSEng2B(){
        if (SimVar.GetSimVarValue("A:ENG N2 RPM:2", "percent")<10) {
            if(this._LightEng2B==false){
                this.triggerMWSWarning();
            }
            this._LightEng2B = true;
        }
        else{
            if(this._LightEng2B==true){
                this.triggerMWSWarning();
            }
            this._LightEng2B = false;
        }
    }
    MWSEng3B(){
        if (SimVar.GetSimVarValue("A:ENG N2 RPM:3", "percent")<10) {
            if(this._LightEng3B==false){
                this.triggerMWSWarning();
            }
            this._LightEng3B = true;
        }
        else{
            if(this._LightEng3B==true){
                this.triggerMWSWarning();
            }
            this._LightEng3B = false;
        }
    }
    MWSEng4B(){
        if (SimVar.GetSimVarValue("A:ENG N2 RPM:4", "percent")<10) {
            if(this._LightEng4B==false){
                this.triggerMWSWarning();
            }
            this._LightEng4B = true;
        }
        else{
            if(this._LightEng4B==true){
                this.triggerMWSWarning();
            }
            this._LightEng4B = false;
        }
    }
    MWSThrot(){
        if (SimVar.GetSimVarValue("L:THROTTLE_MASTER_SWITCH_1", "number")==1 || SimVar.GetSimVarValue("L:THROTTLE_MASTER_SWITCH_2", "number")==1) {
            if(this._LightThrot==false){
                this.triggerMWSWarning();
            }
            this._LightThrot = true;
        }
        else{
            if(this._LightThrot==true){
                this.triggerMWSWarning();
            }
            this._LightThrot = false;
        }
    }
    MWSThrottle(){
        if (SimVar.GetSimVarValue("L:THROTTLE_MASTER_SWITCH_3", "number")==1 || SimVar.GetSimVarValue("L:THROTTLE_MASTER_SWITCH_4", "number")==1) {
            if(this._LightThrottle==false){
                this.triggerMWSWarning();
            }
            this._LightThrottle = true;
        }
        else{
            if(this._LightThrottle==true){
                this.triggerMWSWarning();
            }
            this._LightThrottle = false;
        }
    }
    MWSPress(){
        if (SimVar.GetSimVarValue("A:PRESSURIZATION CABIN ALTITUDE", "Feet")>10000) {
            if(this._LightPress==false){
                this.triggerMWSWarning();
            }
            this._LightPress = true;
        }
        else{
            if(this._LightPress==true){
                this.triggerMWSWarning();
            }
            this._LightPress = false;
        }
    }
    MWSFuel(){
        if (SimVar.GetSimVarValue("A:FUELSYSTEM TANK LEVEL:3", "Percent")<20 | SimVar.GetSimVarValue("A:FUELSYSTEM TANK LEVEL:4", "Percent")<20 | SimVar.GetSimVarValue("A:FUELSYSTEM TANK LEVEL:5", "Percent")<20 | SimVar.GetSimVarValue("A:FUELSYSTEM TANK LEVEL:6", "Percent")<20) {
            if(this._LightFuel==false){
                this.triggerMWSWarning();
            }
            this._LightFuel = true;
        }
        else{
            if(this._LightFuel==true){
                this.triggerMWSWarning();
            }
            this._LightFuel = false;
        }
    }
    MWSElec1(){
        if (SimVar.GetSimVarValue("A:ELECTRICAL GENALT BUS VOLTAGE:1", "Volts")<2 || SimVar.GetSimVarValue("A:ELECTRICAL GENALT BUS VOLTAGE:2", "Volts")<2 || SimVar.GetSimVarValue("A:ELECTRICAL GENALT BUS VOLTAGE:3", "Volts")<2 || SimVar.GetSimVarValue("A:ELECTRICAL GENALT BUS VOLTAGE:4", "Volts")<2) {
            if(this._LightElec1==false){
                this.triggerMWSWarning();
            }
            this._LightElec1 = true;
        }
        else{
            if(this._LightElec1==true){
                this.triggerMWSWarning();
            }
            this._LightElec1 = false;
        }
    }
    MWSInt1A(){
        if (SimVar.GetSimVarValue("L:RMP_AUTO_1", "Bool")) {
            if(this._LightInt1A==false){
                this.triggerMWSWarning();
            }
            this._LightInt1A = true;
        }
        else{
            if(this._LightInt1A==true){
                this.triggerMWSWarning();
            }
            this._LightInt1A = false;
        }
    }
    MWSInt2A(){
        if (SimVar.GetSimVarValue("L:RMP_AUTO_2", "Bool")) {
            if(this._LightInt2A==false){
                this.triggerMWSWarning();
            }
            this._LightInt2A = true;
        }
        else{
            if(this._LightInt2A==true){
                this.triggerMWSWarning();
            }
            this._LightInt2A = false;
        }
    }
    MWSInt3A(){
        if (SimVar.GetSimVarValue("L:RMP_AUTO_3", "Bool")) {
            if(this._LightInt3A==false){
                this.triggerMWSWarning();
            }
            this._LightInt3A = true;
        }
        else{
            if(this._LightInt3A==true){
                this.triggerMWSWarning();
            }
            this._LightInt3A = false;
        }
    }
    MWSInt4A(){
        if (SimVar.GetSimVarValue("L:RMP_AUTO_4", "Bool")) {
            if(this._LightInt4A==false){
                this.triggerMWSWarning();
            }
            this._LightInt4A = true;
        }
        else{
            if(this._LightInt4A==true){
                this.triggerMWSWarning();
            }
            this._LightInt4A = false;
        }
    }
    MWS_M_CG(){
        let CG = parseFloat(SimVar.GetSimVarValue("A:CG PERCENT", "percent"));
        let Mach = parseFloat(SimVar.GetSimVarValue("A:AIRSPEED MACH", "mach"));
        let CG_Aft = parseInt(SimVar.GetSimVarValue("L:TO_CG_SWITCH", "bool"));
        if (Utils.Clamp((Mach-0.4)*80, 25+CG_Aft*5, 100)*0.08 + 49.5 >= CG ||
            Utils.Clamp((Mach-0.4)*80, 25+CG_Aft*5, 100)*0.08 + 51.5 <= CG) {
            if(this._LightMCG==false){
                this.triggerMWSWarning();
            }
            this._LightMCG = true;
        }
        else{
            if(this._LightMCG==true){
                this.triggerMWSWarning();
            }
            this._LightMCG = false;
        }
    }


    // onFlightPhaseChanged() {
    // if (this.currentFlightPhase === FlightPhase.FLIGHT_PHASE_CLIMB) {
    // if (isFinite(this.preSelectedClbSpeed)) {
    // this.setAPSelectedSpeed(this.preSelectedClbSpeed, Aircraft.A320_Neo);
    // SimVar.SetSimVarValue("K:SPEED_SLOT_INDEX_SET", "number", 1);
    // }
    // }
    // else if (this.currentFlightPhase === FlightPhase.FLIGHT_PHASE_CRUISE) {
    // if (isFinite(this.preSelectedCrzSpeed)) {
    // this.setAPSelectedSpeed(this.preSelectedCrzSpeed, Aircraft.A320_Neo);
    // SimVar.SetSimVarValue("K:SPEED_SLOT_INDEX_SET", "number", 1);
    // }
    // }
    // else if (this.currentFlightPhase === FlightPhase.FLIGHT_PHASE_DESCENT) {
    // if (isFinite(this.preSelectedDesSpeed)) {
    // this.setAPSelectedSpeed(this.preSelectedDesSpeed, Aircraft.A320_Neo);
    // SimVar.SetSimVarValue("K:SPEED_SLOT_INDEX_SET", "number", 1);
    // }
    // }

    onInputAircraftSpecific(input) {
        if (input === "DIR") {
            if (this.onDir) {
                this.onDir();
            }
            return true;
        }
        else if (input === "PROG") {
            if (this.onProg) {
                this.onProg();
            }
            return true;
        }
        else if (input === "PERF") {
            if (this.onPerf) {
                this.onPerf();
            }
            return true;
        }
        else if (input === "INIT") {
            if (this.onInit) {
                this.onInit();
            }
            return true;
        }
        else if (input === "DATA") {
            if (this.onData) {
                this.onData();
            }
            return true;
        }
        else if (input === "FPLN") {
            if (this.onFpln) {
                this.onFpln();
            }
            return true;
        }
        else if (input === "RAD") {
            if (this.onRad) {
                this.onRad();
            }
            return true;
        }
        else if (input === "FUEL") {
            if (this.onFuel) {
                this.onFuel();
            }
            return true;
        }
        else if (input === "SEC") {
            if (this.onSec) {
                this.onSec();
            }
            return true;
        }
        else if (input === "ATC") {
            if (this.onAtc) {
                this.onAtc();
            }
            return true;
        }
        else if (input === "MCDU") {
            if (this.onMcdu) {
                this.onMcdu();
            }
            return true;
        }
        else if (input === "AIRPORT") {
            if (this.onAirport) {
                this.onAirport();
            }
            return true;
        }
        else if (input === "UP") {
            if (this.onUp) {
                this.onUp();
            }
            return true;
        }
        else if (input === "DOWN") {
            if (this.onDown) {
                this.onDown();
            }
            return true;
        }
        else if (input === "LEFT") {
            if (this.onLeft) {
                this.onLeft();
            }
            return true;
        }
        else if (input === "RIGHT") {
            if (this.onRight) {
                this.onRight();
            }
        }
        else if (input === "OVFY") {
            if (this.onOvfy) {
                this.onOvfy();
            }
            return true;
        }
        return false;
    }
    clearDisplay() {
        super.clearDisplay();
        this.onUp = undefined;
        this.onDown = undefined;
        this.onLeft = undefined;
        this.onRight = undefined;
    }
    getOrSelectWaypointByIdent(ident, callback) {
        this.dataManager.GetWaypointsByIdent(ident).then((waypoints) => {
            if (!waypoints || waypoints.length === 0) {
                return callback(undefined);
            }
            if (waypoints.length === 1) {
                return callback(waypoints[0]);
            }
            A320_Neo_CDU_SelectWptPage.ShowPage(this, waypoints, callback);
        });
    }
    _getIndexFromTemp(temp) {
        if (temp < -10)
            return 0;
        if (temp < 0)
            return 1;
        if (temp < 10)
            return 2;
        if (temp < 20)
            return 3;
        if (temp < 30)
            return 4;
        if (temp < 40)
            return 5;
        if (temp < 43)
            return 6;
        if (temp < 45)
            return 7;
        if (temp < 47)
            return 8;
        if (temp < 49)
            return 9;
        if (temp < 51)
            return 10;
        if (temp < 53)
            return 11;
        if (temp < 55)
            return 12;
        if (temp < 57)
            return 13;
        if (temp < 59)
            return 14;
        if (temp < 61)
            return 15;
        if (temp < 63)
            return 16;
        if (temp < 65)
            return 17;
        if (temp < 66)
            return 18;
        return 19;
    }
    _computeV1Speed() {
        let runwayCoef = 1.0;
        {
            let runway = this.flightPlanManager.getDepartureRunway();
            if (!runway) {
                runway = this.flightPlanManager.getDetectedCurrentRunway();
            }
            console.log(runway);
            if (runway) {
                let f = (runway.length - 1500) / (2500 - 1500);
                runwayCoef = Utils.Clamp(f, 0, 1);
            }
        }
        let dWeightCoeff = (this.getWeight(true) - 100) / (175 - 100);
        dWeightCoeff = Utils.Clamp(dWeightCoeff, 0, 1);
        dWeightCoeff = 0.8 + (1.1 - 0.8) * dWeightCoeff;
        let flapsHandleIndex = Simplane.getFlapsHandleIndex();
        let temp = SimVar.GetSimVarValue("AMBIENT TEMPERATURE", "celsius");
        let index = this._getIndexFromTemp(temp);
        console.log("Index From Temp = " + index);
        let min = A320_Neo_CDU_MainDisplay._v1sConf1[index][0];
        let max = A320_Neo_CDU_MainDisplay._v1sConf1[index][1];
        this.v1Speed = min * (1 - runwayCoef) + max * runwayCoef;
        this.v1Speed *= dWeightCoeff;
        this.v1Speed -= flapsHandleIndex * 2;
        this.v1Speed = Math.round(this.v1Speed);
        SimVar.SetSimVarValue("L:AIRLINER_V1_SPEED", "Knots", this.v1Speed);
        console.log("Computed V1Speed = " + this.v1Speed);
    }
    _getComputedVRSpeed() {
        let runwayCoef = 1.0;
        {
            let runway = this.flightPlanManager.getDepartureRunway();
            if (!runway) {
                runway = this.flightPlanManager.getDetectedCurrentRunway();
            }
            console.log(runway);
            if (runway) {
                let f = (runway.length - 1500) / (2500 - 1500);
                runwayCoef = Utils.Clamp(f, 0, 1);
            }
        }
        let dWeightCoeff = (this.getWeight(true) - 100) / (175 - 100);
        dWeightCoeff = Utils.Clamp(dWeightCoeff, 0, 1);
        dWeightCoeff = 0.795 + (1.085 - 0.795) * dWeightCoeff;
        let flapsHandleIndex = Simplane.getFlapsHandleIndex();
        let temp = SimVar.GetSimVarValue("AMBIENT TEMPERATURE", "celsius");
        let index = this._getIndexFromTemp(temp);
        console.log("Index From Temp = " + index);
        let min = A320_Neo_CDU_MainDisplay._vRsConf1[index][0];
        let max = A320_Neo_CDU_MainDisplay._vRsConf1[index][1];
        let vRSpeed = min * (1 - runwayCoef) + max * runwayCoef;
        vRSpeed *= dWeightCoeff;
        vRSpeed -= flapsHandleIndex * 2;
        vRSpeed = Math.round(vRSpeed);
        return vRSpeed;
    }
    _computeVRSpeed() {
        this.vRSpeed = this._getComputedVRSpeed();
        SimVar.SetSimVarValue("L:AIRLINER_VR_SPEED", "Knots", this.vRSpeed);
        SimVar.SetSimVarValue("FLY ASSISTANT TAKEOFF SPEED ESTIMATED", "Knots", this.vRSpeed);
        console.log("Computed VRSpeed = " + this.vRSpeed);
    }
    updateFlyAssistantTakeOffEstimatedSpeed() {
        let vRSpeed = this._getComputedVRSpeed();
        SimVar.SetSimVarValue("FLY ASSISTANT TAKEOFF SPEED ESTIMATED", "Knots", vRSpeed);
    }
    _computeV2Speed() {
        let runwayCoef = 1.0;
        {
            let runway = this.flightPlanManager.getDepartureRunway();
            if (!runway) {
                runway = this.flightPlanManager.getDetectedCurrentRunway();
            }
            console.log(runway);
            if (runway) {
                let f = (runway.length - 1500) / (2500 - 1500);
                runwayCoef = Utils.Clamp(f, 0, 1);
            }
        }
        let dWeightCoeff = (this.getWeight(true) - 100) / (175 - 100);
        dWeightCoeff = Utils.Clamp(dWeightCoeff, 0, 1);
        dWeightCoeff = 0.81 + (1.06 - 0.81) * dWeightCoeff;
        let flapsHandleIndex = Simplane.getFlapsHandleIndex();
        let temp = SimVar.GetSimVarValue("AMBIENT TEMPERATURE", "celsius");
        let index = this._getIndexFromTemp(temp);
        console.log("Index From Temp = " + index);
        let min = A320_Neo_CDU_MainDisplay._v2sConf1[index][0];
        let max = A320_Neo_CDU_MainDisplay._v2sConf1[index][1];
        this.v2Speed = min * (1 - runwayCoef) + max * runwayCoef;
        this.v2Speed *= dWeightCoeff;
        this.v2Speed -= flapsHandleIndex * 2;
        this.v2Speed = Math.round(this.v2Speed);
        SimVar.SetSimVarValue("L:AIRLINER_V2_SPEED", "Knots", this.v2Speed);
        console.log("Computed V2Speed = " + this.v2Speed);
    }
    getThrustTakeOffLimit() {
        if (this.perfTOTemp <= 10) {
            return 119.8;
        }
        if (this.perfTOTemp <= 40) {
            return 116.8;
        }
        if (this.perfTOTemp <= 45) {
            return 114.2;
        }
        if (this.perfTOTemp <= 50) {
            return 106.5;
        }
        if (this.perfTOTemp <= 55) {
            return 102.8;
        }
        return 100.4;
    }
    getThrustClimbLimit() {
        return this.getThrustTakeOffLimit();
    }
    isAirspeedManaged() {
        // return SimVar.GetSimVarValue("AUTOPILOT SPEED SLOT INDEX", "number") === 2;
    }
    isAirspeedSelected() {
        // return SimVar.GetSimVarValue("AUTOPILOT SPEED SLOT INDEX", "number") === 1;
    }
    isAltitudeManaged() {
        // return SimVar.GetSimVarValue("AUTOPILOT ALTITUDE SLOT INDEX", "number") === 2;
    }
    isAltitudeSelected() {
        // return SimVar.GetSimVarValue("AUTOPILOT ALTITUDE SLOT INDEX", "number") === 1;
    }
    isHeadingManaged() {
        // return SimVar.GetSimVarValue("AUTOPILOT HEADING SLOT INDEX", "number") === 2;
    }
    isHeadingSelected() {
        // return SimVar.GetSimVarValue("AUTOPILOT HEADING SLOT INDEX", "number") === 1;
    }
    isVerticalSpeedManaged() {
        // return SimVar.GetSimVarValue("AUTOPILOT VS SLOT INDEX", "number") === 2;
    }
    isVerticalSpeedSelected() {
        // return SimVar.GetSimVarValue("AUTOPILOT VS SLOT INDEX", "number") === 1;
    }
    updateAutopilot() {
        // let now = performance.now();
        // let dt = now - this._lastUpdateAPTime;
        // let apLogicOn = (this._apMasterStatus || Simplane.getAutoPilotFlightDirectorActive(1));
        // this._lastUpdateAPTime = now;
        // if (isFinite(dt)) {
        // this.updateAutopilotCooldown -= dt;
        // }
        // if (SimVar.GetSimVarValue("L:AIRLINER_FMC_FORCE_NEXT_UPDATE", "number") === 1) {
        // SimVar.SetSimVarValue("L:AIRLINER_FMC_FORCE_NEXT_UPDATE", "number", 0);
        // this.updateAutopilotCooldown = -1;
        // }
        // if (apLogicOn && this.currentFlightPhase >= FlightPhase.FLIGHT_PHASE_TAKEOFF) {
        // if (Simplane.getAutoPilotHeadingManaged()) {
        // let heading = SimVar.GetSimVarValue("GPS COURSE TO STEER", "degree", "FMC");
        // let bSlewMode = SimVar.GetSimVarValue("IS SLEW ACTIVE", "boolean", "FMC");
        // if (isFinite(heading) && !bSlewMode) {
        // Coherent.call("HEADING_BUG_SET", 2, heading);
        // }
        // }
        // }
        // if (this.updateAutopilotCooldown < 0) {
        // let currentApMasterStatus = SimVar.GetSimVarValue("AUTOPILOT MASTER", "boolean");
        // if (currentApMasterStatus != this._apMasterStatus) {
        // this._apMasterStatus = currentApMasterStatus;
        // apLogicOn = (this._apMasterStatus || Simplane.getAutoPilotFlightDirectorActive(1));
        // this._forceNextAltitudeUpdate = true;
        // console.log("Enforce AP in Altitude Lock mode. Cause : AP Master Status has changed.");
        // if (this._apMasterStatus) {
        // if (this.flightPlanManager.getWaypointsCount() === 0) {
        // this._onModeSelectedAltitude();
        // this._onModeSelectedHeading();
        // this._setSlotOne();
        // }
        // }
        // }
        // if (apLogicOn) {


        // }
        // let currentAltitude = Simplane.getAltitude();
        // let groundSpeed = Simplane.getGroundSpeed();
        // let aptargetAltitude = Simplane.getAutoPilotAltitudeLockValue("feet");
        // let showTopOfClimb = false;
        // let topOfClimbLlaHeading;
        // let planeHeading = Simplane.getHeadingMagnetic();
        // let planeCoordinates = new LatLong(SimVar.GetSimVarValue("PLANE LATITUDE", "degree latitude"), SimVar.GetSimVarValue("PLANE LONGITUDE", "degree longitude"));
        // if (aptargetAltitude > currentAltitude + 40) {
        // let vSpeed = Simplane.getVerticalSpeed();
        // let climbDuration = (aptargetAltitude - currentAltitude) / vSpeed / 60;
        // let climbDistance = climbDuration * groundSpeed;
        // if (climbDistance > 1) {
        // topOfClimbLlaHeading = this.flightPlanManager.getCoordinatesHeadingAtDistanceAlongFlightPlan(climbDistance);
        // if (topOfClimbLlaHeading) {
        // showTopOfClimb = true;
        // }
        // }
        // }
        // if (showTopOfClimb) {
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_SHOW_TOP_CLIMB", "number", 1);
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_LAT_TOP_CLIMB", "number", topOfClimbLlaHeading.lla.lat);
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_LONG_TOP_CLIMB", "number", topOfClimbLlaHeading.lla.long);
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_HEADING_TOP_CLIMB", "number", topOfClimbLlaHeading.heading);
        // }
        // else {
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_SHOW_TOP_CLIMB", "number", 0);
        // }
        // if (this.currentFlightPhase >= FlightPhase.FLIGHT_PHASE_CLIMB) {
        // let activeWaypoint = this.flightPlanManager.getActiveWaypoint(true);
        // if (activeWaypoint != this._activeWaypoint) {
        // console.log("Update FMC Active Waypoint");
        // if (this._activeWaypoint) {
        // this._activeWaypoint.altitudeWasReached = Simplane.getAltitudeAboveGround();
        // this._activeWaypoint.timeWasReached = SimVar.GetGlobalVarValue("LOCAL TIME", "seconds");
        // this._activeWaypoint.fuelWasReached = SimVar.GetSimVarValue("FUEL TOTAL QUANTITY", "gallons") * SimVar.GetSimVarValue("FUEL WEIGHT PER GALLON", "kilograms") / 1000;
        // }
        // this._activeWaypoint = activeWaypoint;
        // }
        // }
        // SimVar.SetSimVarValue("SIMVAR_AUTOPILOT_AIRSPEED_MIN_CALCULATED", "knots", Simplane.getStallProtectionMinSpeed());
        // SimVar.SetSimVarValue("SIMVAR_AUTOPILOT_AIRSPEED_MAX_CALCULATED", "knots", Simplane.getMaxSpeed(Aircraft.A320_Neo));
        // if (this.isAltitudeManaged()) {
        // let prevWaypoint = this.flightPlanManager.getPreviousActiveWaypoint();
        // let nextWaypoint = this.flightPlanManager.getActiveWaypoint();
        // if (prevWaypoint && nextWaypoint) {
        // let targetAltitude = nextWaypoint.legAltitude1;
        // if (nextWaypoint.legAltitudeDescription === 4) {
        // targetAltitude = Math.max(nextWaypoint.legAltitude1, nextWaypoint.legAltitude2);
        // }
        // let showTopOfDescent = false;
        // let topOfDescentLat;
        // let topOfDescentLong;
        // let topOfDescentHeading;
        // this._hasReachedTopOfDescent = true;
        // if (currentAltitude > targetAltitude + 40) {
        // let vSpeed = Math.abs(Math.min(0, Simplane.getVerticalSpeed()));
        // if (vSpeed < 200) {
        // vSpeed = 2000;
        // }
        // let descentDuration = Math.abs(targetAltitude - currentAltitude) / vSpeed / 60;
        // let descentDistance = descentDuration * groundSpeed;
        // let distanceToTarget = Avionics.Utils.computeGreatCircleDistance(prevWaypoint.infos.coordinates, nextWaypoint.infos.coordinates);
        // showTopOfDescent = true;
        // let f = 1 - descentDistance / distanceToTarget;
        // topOfDescentLat = Avionics.Utils.lerpAngle(prevWaypoint.infos.lat, nextWaypoint.infos.lat, f);
        // topOfDescentLong = Avionics.Utils.lerpAngle(prevWaypoint.infos.long, nextWaypoint.infos.long, f);
        // topOfDescentHeading = nextWaypoint.bearingInFP;
        // if (distanceToTarget + 1 > descentDistance) {
        // this._hasReachedTopOfDescent = false;
        // }
        // }
        // if (showTopOfDescent) {
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_SHOW_TOP_DSCNT", "number", 1);
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_LAT_TOP_DSCNT", "number", topOfDescentLat);
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_LONG_TOP_DSCNT", "number", topOfDescentLong);
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_HEADING_TOP_DSCNT", "number", topOfDescentHeading);
        // }
        // else {
        // SimVar.SetSimVarValue("L:AIRLINER_FMS_SHOW_TOP_DSCNT", "number", 0);
        // }
        // let selectedAltitude = Simplane.getAutoPilotSelectedAltitudeLockValue("feet");
        // if (!this.flightPlanManager.getIsDirectTo() &&
        // isFinite(nextWaypoint.legAltitude1) &&
        // nextWaypoint.legAltitude1 < 20000 &&
        // nextWaypoint.legAltitude1 > selectedAltitude &&
        // Simplane.getAltitude() > nextWaypoint.legAltitude1 - 200) {
        // Coherent.call("AP_ALT_VAR_SET_ENGLISH", 2, nextWaypoint.legAltitude1, this._forceNextAltitudeUpdate);
        // this._forceNextAltitudeUpdate = false;
        // SimVar.SetSimVarValue("L:AP_CURRENT_TARGET_ALTITUDE_IS_CONSTRAINT", "number", 1);
        // }
        // else {
        // let altitude = Simplane.getAutoPilotSelectedAltitudeLockValue("feet");
        // if (isFinite(altitude)) {
        // Coherent.call("AP_ALT_VAR_SET_ENGLISH", 2, altitude, this._forceNextAltitudeUpdate);
        // this._forceNextAltitudeUpdate = false;
        // SimVar.SetSimVarValue("L:AP_CURRENT_TARGET_ALTITUDE_IS_CONSTRAINT", "number", 0);
        // }
        // }
        // }
        // else {
        // let altitude = Simplane.getAutoPilotSelectedAltitudeLockValue("feet");
        // if (isFinite(altitude)) {
        // Coherent.call("AP_ALT_VAR_SET_ENGLISH", 2, altitude, this._forceNextAltitudeUpdate);
        // this._forceNextAltitudeUpdate = false;
        // SimVar.SetSimVarValue("L:AP_CURRENT_TARGET_ALTITUDE_IS_CONSTRAINT", "number", 0);
        // }
        // }
        // }
        // if (!this.flightPlanManager.isActiveApproach()) {
        // if (this.flightPlanManager.getWaypointsCount() > 3) {
        // let activeWaypoint = this.flightPlanManager.getActiveWaypoint();
        // let nextActiveWaypoint = this.flightPlanManager.getNextActiveWaypoint();
        // if (activeWaypoint && nextActiveWaypoint) {
        // let pathAngle = nextActiveWaypoint.bearingInFP - activeWaypoint.bearingInFP;
        // while (pathAngle < 180) {
        // pathAngle += 360;
        // }
        // while (pathAngle > 180) {
        // pathAngle -= 360;
        // }
        // let absPathAngle = 180 - Math.abs(pathAngle);
        // let airspeed = Simplane.getIndicatedSpeed();
        // if (airspeed < 400) {
        // let turnRadius = airspeed * 360 / (1091 * 0.36 / airspeed) / 3600 / 2 / Math.PI;
        // let activateDistance = Math.pow(90 / absPathAngle, 1.6) * turnRadius * 1.2;
        // let distanceToActive = Avionics.Utils.computeGreatCircleDistance(planeCoordinates, activeWaypoint.infos.coordinates);
        // if (distanceToActive < activateDistance) {
        // this.flightPlanManager.setActiveWaypointIndex(this.flightPlanManager.getActiveWaypointIndex() + 1);
        // }
        // }
        // }
        // }
        // }
        // if (this.isAirspeedManaged()) {
        // let speed = this.getMaxCrzSpeed();
        // this.setAPManagedSpeed(speed, Aircraft.A320_Neo);
        // }
        // this.updateAutopilotCooldown = this._apCooldown;
        // }
    }
}
A320_Neo_CDU_MainDisplay._v1sConf1 = [
    [195, 199],
    [193, 191],
    [191, 192],
    [189, 190],
    [187, 197],
    [186, 195],
    [184, 193],
    [184, 192],
    [183, 192],
    [183, 193],
    [183, 194],
    [182, 195],
    [182, 196],
    [182, 196],
    [182, 197],
    [181, 198],
    [181, 198],
    [181, 199],
    [180, 200],
    [180, 200],
];
A320_Neo_CDU_MainDisplay._v1sConf2 = [
    [180, 206],
    [178, 204],
    [177, 201],
    [175, 199],
    [173, 197],
    [172, 195],
    [171, 193],
    [170, 193],
    [170, 193],
    [170, 192],
    [169, 192],
    [169, 192],
    [169, 192],
    [169, 191],
    [168, 191],
    [168, 191],
    [168, 190],
    [168, 190],
    [167, 190],
    [167, 190],
];
A320_Neo_CDU_MainDisplay._vRsConf1 = [
    [196, 210],
    [194, 210],
    [193, 209],
    [191, 208],
    [189, 206],
    [187, 204],
    [186, 202],
    [185, 201],
    [185, 201],
    [184, 201],
    [184, 201],
    [183, 201],
    [183, 201],
    [182, 200],
    [182, 201],
    [181, 201],
    [181, 200],
    [181, 200],
    [180, 201],
    [180, 200],
];
A320_Neo_CDU_MainDisplay._vRsConf2 = [
    [180, 208],
    [178, 206],
    [177, 204],
    [175, 202],
    [173, 200],
    [172, 198],
    [171, 197],
    [170, 196],
    [170, 196],
    [170, 195],
    [169, 195],
    [169, 194],
    [169, 194],
    [169, 193],
    [168, 193],
    [168, 192],
    [168, 192],
    [168, 191],
    [167, 191],
    [167, 190],
];
A320_Neo_CDU_MainDisplay._v2sConf1 = [
    [202, 205],
    [200, 205],
    [198, 204],
    [196, 203],
    [194, 201],
    [193, 209],
    [191, 207],
    [190, 206],
    [190, 206],
    [189, 206],
    [189, 205],
    [188, 205],
    [188, 205],
    [187, 205],
    [187, 205],
    [186, 205],
    [186, 205],
    [186, 205],
    [185, 205],
    [185, 205],
];
A320_Neo_CDU_MainDisplay._v2sConf2 = [
    [185, 210],
    [183, 210],
    [182, 208],
    [180, 207],
    [179, 205],
    [177, 203],
    [177, 201],
    [176, 200],
    [175, 200],
    [175, 199],
    [174, 199],
    [174, 198],
    [174, 198],
    [173, 197],
    [173, 196],
    [173, 196],
    [173, 195],
    [172, 195],
    [172, 194],
    [171, 194],
];
registerInstrument("a320-neo-cdu-main-display", A320_Neo_CDU_MainDisplay);
//# sourceMappingURL=A320_Neo_CDU_MainDisplay.js.map