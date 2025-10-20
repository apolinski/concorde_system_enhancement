class BR_CIVA_INS extends BaseInstrument {

    constructor() {
        super();
        this._isConnected = false;

    };

    get templateID() { return "BR_CIVA_INS" };

    // get isInteractive() { return true };

    connectedCallback() {
        super.connectedCallback();
        this._isConnected = true;

        this.debugMode = true;

        this.programIdentifier = "CIV-A-21";
        this.programIdentifierList = {
            "CIV-A-20": "11-05",
            "CIV-A-21": "11-06",
            "CIV-A-II-20": "12-02",
            "CIV-A-HHS-20": "20-01",
        };

        //Set the intercept angle for the Auto-Pilot Heading
        this.minIntercept = 15;
        this.maxIntercept = 30;
        this.interceptAngle = this.minIntercept;
        this.xtkTolerance = 0.01 //0.01; //Nm

        //Get all of our display items.
        this.MainFrame = this.getChildById("MainFrame");

        this.inputLeftFrame = this.getChildById("LeftFrame_Content");
        this.displayLeftFrame = this.getChildById("LeftFrame_Content");
        this.LeftFrameDeg = this.getChildById("LeftFrame_Deg");
        this.LeftN = this.getChildById("LeftN");
        this.LeftS = this.getChildById("LeftS");

        this.displayRightFrame = this.getChildById("RightFrame_Content");
        this.RightE = this.getChildById("RightE");
        this.RightW = this.getChildById("RightW");
        this.RightFrameDeg = this.getChildById("RightFrame_Deg");

        this.toFrom = this.getChildById("TO_FROM_Content");
        this.setElementVisibility(this.toFrom, 0);  //init to hidden

        //Reset test status
        this.testOutput = false;
        this.TEST(false)

        //Initialise all our variables  
        this.modeSelect = SimVar.GetSimVarValue("L:BR_INS_KNOB_MODE_SELECTOR", "number");       // 0 = Off, 1 = STDBY, 2 = Align, 3 = Nav, 4 = ATT REF
        this.dataSelector = SimVar.GetSimVarValue("L:BR_INS_KNOB_DATA_SELECTOR", "number");     // TK-GS, HDG-DA, XTK-TKE, POS, WPT, DIST/TIME, WIND, DSR_TRK_STS, TEST
        this.switchAutoMan = SimVar.GetSimVarValue("L:BR_INS_KNOB_AUTOMAN", "number");          //RMT, MAN, AUTO
        
        //Update the Brightness value for the displays
        this.brightnessKnob = (Math.max(10 - SimVar.GetSimVarValue("L:BR_INS_KNOB_DIM", "number"), this.minBrightness) * (100 / 9));

        this.annunciators = {
            cdu_alert: false,
            cdu_batt: false,
            cdu_warn: false,
            cdu_insert: false,
            cdu_1: false,
            cdu_2: false,
            cdu_3: false,
            cdu_4: false,
            cdu_5: false,
            cdu_6: false,
            cdu_7: false,
            cdu_8: false,
            cdu_9: false,
            cdu_hold: false,
            cdu_0: false,
            cdu_clear: false,
            cdu_tk_chg: false,

            msu_batt: false,
            msu_readyNav: false,
        }

        this.minBrightness = 2; //20%

        this.insModeStatus = 9;
        this.alignModeStart = Date.now();
        this.alignModeEnd = Date.now();
        this.alignStart = false;

        //Set an initial position to 0,0 and flag initPosZero 
        this.initialPos = { lat: 0, long: 0 };
        this.initPosZero = true;

        this.button = {
            alert: false,
            batt: false,
            warn: false,
            insertState: 0, // 0 = Off, 1 = Left Frame, 2 = Right Frame
            clear: false,
            hold: false,
            tk_chg: false,
            remote: false,
            remote_lock: (SimVar.GetSimVarValue("L:BR_INS_BUTTON_REMOTE_LOCK", "number")==1 )?true:false,
        }

        //
        this.flightPlanLoading = false;

        //Input frame
        this.inputFrame = 'left';
        this.inputDirection = 0;

        this.inputLeftFrame = [0, 0, 0, 0, 0];
        this.inputLeftFrameIndex = this.inputLeftFrame.length;
        this.inputLeftFrameDirection = '';

        this.inputRightFrame = [0, 0, 0, 0, 0, 0];
        this.inputRightFrameIndex = this.inputRightFrame.length;
        this.inputRightFrameDirection = '';


        // this.flightPlan = [{
        //     "lat": roundToFourDecimals(SimVar.GetSimVarValue("L:BR_INS_CURRENT_POS_LAT", "number")),
        //     "long": roundToFourDecimals(SimVar.GetSimVarValue("L:BR_INS_CURRENT_POS_LONG", "number")),
        //     "ident": "CurPos"
        //}]; //this takes up the zero position in the fligtplan array which is the current position
        
        this.flightPlan = [{
            "lat": roundToFourDecimals(SimVar.GetSimVarValue("L:BR_INS_CURRENT_POS_LAT", "number")),
            "long": roundToFourDecimals(SimVar.GetSimVarValue("L:BR_INS_CURRENT_POS_LONG", "number")),
            "ident": "CurPos"
        },
        {
            "lat": 0,
            "long": 0,
            "ident": "wpt1"
        },
        {
            "lat": 0,
            "long": 0,
            "ident": "wpt2"
        },
        {
            "lat": 0,
            "long": 0,
            "ident": "wpt3"
        },
        {
            "lat": 0,
            "long": 0,
            "ident": "wpt4"
        },
        {
            "lat": 0,
            "long": 0,
            "ident": "wpt5"
        },
        {
            "lat": 0,
            "long": 0,
            "ident": "wpt6"
        },
        {
            "lat": 0,
            "long": 0,
            "ident": "wpt7"
        },
        {
            "lat": 0,
            "long": 0,
            "ident": "wpt8"
        },
        {
            "lat": 0,
            "long": 0,
            "ident": "wpt9"
        },
        ]; //inits 0th waypoint to current position, and all other waypoints to 0

        this.wptFrom = 1;
        this.wptTo = 2;
        this.navWPTIndex = 1;
        this.displayWPT = 0;

        //Init the Current Pos from the last time the aircraft was loaded
        this.currentPosition = {
            "lat": roundToFourDecimals(SimVar.GetSimVarValue("L:BR_INS_CURRENT_POS_LAT", "number")),
            "long": roundToFourDecimals(SimVar.GetSimVarValue("L:BR_INS_CURRENT_POS_LONG", "number")),
            "ident": "CurPos"
        }

        //Init the status codes
        this.navStatus = `-`;
        //Init the error codes
        this.actionCode = `--`;
        this.malfunctionCode = `--`;
        //        
        this.piNumber = `-`;
        this.alignCode = `-`;

    };

    /**
     * @description Load the flightplan from the GPS
     */
    async loadFlightPlan() {
        // if (this.debugMode) { console.log({ msg: `loadFlightPlan Start`, flightPlanLoading: this.flightPlanLoading }); }

        //Display "LOAD FLTPLN"
        //Hide the degree markers
        this.setElementVisibility(this.LeftFrameDeg, 0);
        this.setElementVisibility(this.RightFrameDeg, 0);
        this.updateMainDisplay({
            leftFrame: { content: 'LOAD', direction: '' },
            rightFrame: { content: 'FLTPLN', direction: '' }
        });

        // GetSimVarValue(name, unit, dataSource = "")
        // let ident = SimVar.GetSimVarValue("C:fs9gps:IcaoSearchCurrentIdent", "string", this.gps.instrumentIdentifier);
        let totalWPTS = SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointsNumber", "bool");
        // if (this.debugMode) { console.log({msg:`loadFlightPlan: Total of ${totalWPTS} Waypoints`}); }

        // totalWPTS = (totalWPTS < 9) ? totalWPTS : 9;
        await SimVar.SetSimVarValue("C:fs9gps:FlightPlanWaypointIndex", "number", 0);

        //Retrieve the full flight plan
        let tempFlightplan = []
        //make 100 attempts to load all of the flightplan
        for (let iterations = 0; iterations < 100; iterations++) {
            if(tempFlightplan.length >= totalWPTS){
                if(this.debugMode){
                    console.log({msg:`loadFlightPlan: Total of ${totalWPTS} Waypoints, loaded ${tempFlightplan.length}. Exiting Loop`});
                }
                iterations = 1000;
                continue
            }
            await SimVar.SetSimVarValue("C:fs9gps:FlightPlanWaypointIndex", "number", tempFlightplan.length)

            // SimVar.SetSimVarValue("C:fs9gps:FlightPlanWaypointIndex", "number", index, this.instrument.instrumentIdentifier).then(() => {
            let trueIndex = SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointIndex", "number");
            // if(this.debugMode){ console.log({ msg: `Did it update? ${fpIndex}`, trueIndex }); }
            
            //If the trueIndex is less than (flightplan-1) then FlightPlanWaypointIndex has not updated, try again
            if(trueIndex < tempFlightplan.length ){
                if(this.debugMode){
                    console.log({msg:`loadFlightPlan: True Index (${trueIndex}) doesn't match Count (${tempFlightplan.length-1})`});
                }
                continue
            }

            let wptData = {
                ete: SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointETE", "Seconds"),
                etr: SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointEstimatedTimeRemaining", "Seconds"),
                eta: SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointETA", "Seconds"),
                lat: SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointLatitude", "Degrees"),
                long: SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointLongitude", "Degrees"),
                alt: SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointAltitude", "Feet"),
                ident: SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointIdent", "string"),
                type: SimVar.GetSimVarValue("C:fs9gps:FlightPlanWaypointType", "enum"),
            }
            tempFlightplan.push(wptData);
            if (this.debugMode) {
                console.log({
                    msg: `Waypoint: ${tempFlightplan.length-1}`,
                    trueIndex: trueIndex,
                    ident: wptData.ident,
                    type: wptData.type,
                    lat: wptData.lat,
                    long: wptData.long
                });
            }

            
        }

        //Filter the flightplan for NOT type 5
        let newFlightPlan = [ this.flightPlan[0] ];
        for (let fpIndex = 0; fpIndex < tempFlightplan.length; fpIndex++) {
            //Ignore Type 5 WPT
            if(tempFlightplan[fpIndex].type == 5){
                if(this.debugMode){
                    console.log({ msg: `Ignoring WPT: ${tempFlightplan[fpIndex].ident}` });
                }
                continue
            }
            //continue if flightPlan length > 10
            if( newFlightPlan.length >= 10){
                if(this.debugMode){
                    console.log({ msg: `INS FlightPlan Full ${newFlightPlan.length} - ${tempFlightplan[fpIndex].ident}` });
                }
                continue
            }
            newFlightPlan.push( tempFlightplan[fpIndex] )
        }
        
        //If the flightplan has less than 9 waypoints, insert additional 0,0 waypoints.
        if (this.debugMode) { console.log({ msg: `Checking for empty WPTs:` }); }
        for (let fpIndex = newFlightPlan.length; fpIndex < 10; fpIndex++) {
            newFlightPlan.push({
                ete: 0,
                etr: 0,
                eta: 0,
                lat: 0,
                long: 0,
                alt: 0,
                ident: '',
            });
            if (this.debugMode) {
                console.log({
                    msg: `Waypoint: ${fpIndex}`,
                    ident: newFlightPlan[fpIndex].ident,
                    lat: newFlightPlan[fpIndex].lat,
                    long: newFlightPlan[fpIndex].long
                });
            }
        }

        //Display "LOAD FLTPLN"
        this.updateMainDisplay({
            leftFrame: { content: 'FLTPLN', direction: '' },
            rightFrame: { content: 'LOADED', direction: '' }
        });

        // Update the flightPlan with the new flightPlan
        this.flightPlan = newFlightPlan
        if (this.debugMode) {
            this.debug_output_flightplan();
        }
        

        //Clear the loading flag
        this.button.remote_lock = false;
        // if (this.debugMode) { console.log({ msg: `loadFlightPlan End`, flightPlanLoading: this.flightPlanLoading }); }

    }

    disconnectedCallback() {
        super.disconnectedCallback();
    };

    onInteractionEvent(_args) {
        if (this.isElectricityAvailable()) {
            // if(this.debugMode){
            //     console.log({ function:`onInteractionEvent`, args: _args, length: _args.length, type: typeof _args, case: _args[0] });
            // }

            //If AUTOMAN is in the REMOTE position or if the Mode Select is OFF or Attr, ignore all input
            let failInput = (this.switchAutoMan == 0) || (this.modeSelect == 0) || (this.modeSelect == 4)

            if (failInput) { return }

            switch (_args[0]) {
                case "BR_INS_BUTTON_INSERT":
                    // * Pressing the WYPT CHG key allows the numbers in the FROM-TO display to be changed. 
                    // * 
                    // * If the INSERT key is pressed, the computer will use the navigation leg or DME station defined by the new numbers in all 
                    // * navigation computations. 
                    //If the WYPT_CHG button is active, update the navWPTIndex with the displayWPT
                    if (this.button.tk_chg) {
                        //Update the navWPTIndex with the displayWPT
                        // this.navWPTIndex = this.displayWPT;
                        if(this.InputToFrame != "_"){
                            this.wptFrom=parseInt(this.InputFromFrame);
                            this.wptTo=parseInt(this.InputToFrame);
                            this.button.insertState = 0; //Reset insert state
                            this.button.tk_chg = !this.button.tk_chg //Reset tk_chg state
                            this.annunciators.cdu_tk_chg = this.button.tk_chg;
                            this.annunciators.cdu_insert = false;
                        }
                        break;
                    }

                    //Is the Data Selector POS, WAYPT or DSRTK/STS
                    else if ([3, 4, 7].includes(this.dataSelector)) {

                        switch (this.button.insertState) {
                            case 0: //The previous state of the button was OFF, set to on and Left Frame;
                                // if(this.debugMode){
                                //     console.log({ function:`Left Frame INSERT` });
                                // }
                                this.inputFrame = 'left';
                                this.button.insertState = 1;
                                this.lightNumPad(0);
                                this.annunciators.cdu_insert = true;
                                this.annunciators.cdu_2 = true;
                                this.annunciators.cdu_8 = true;


                                //Init the input frame.
                                switch (this.dataSelector) {
                                    case 3:
                                        this.inputLeftFrame = [0, 0, 0, 0, 0];
                                        this.inputRightFrame = [0, 0, 0, 0, 0, 0];;
                                        break;
                                    case 4:

                                        let wptLat = this.convertDEGToDMS(this.flightPlan[this.displayWPT].lat, 'lat');
                                        let wptLong = this.convertDEGToDMS(this.flightPlan[this.displayWPT].long, 'long');
                                        let leftContent = this.formatDMS(wptLat, 'lat');
                                        let rightContent = this.formatDMS(wptLong, 'long');
                                        displayContent.rightFrame.direction = wptLong.direction;

                                        this.inputLeftFrame = [leftContent[0], leftContent[1], leftContent[2], leftContent[3], leftContent[4]];
                                        this.inputRightFrame = [rightContent[0], rightContent[1], rightContent[2], rightContent[3], rightContent[4], rightContent[5]];
                                        break;
                                }

                                break;
                            case 1: //Previous state was input for Left Frame, change to Right Frame
                                // if(this.debugMode){
                                //     console.log({ function:`Right Frame INSERT` });
                                // }
                                this.inputFrame = 'right';
                                this.button.insertState = 2;
                                this.lightNumPad(0);
                                this.annunciators.cdu_insert = true;
                                this.annunciators.cdu_4 = true;
                                this.annunciators.cdu_6 = true;
                                break;
                            case 2: //Previous state was input for Right Frame, change to off and Left Frame
                                // if(this.debugMode){
                                //     console.log({ function:`Clear INSERT` });
                                // }
                                this.inputFrame = 'left';
                                this.button.insertState = 0;
                                this.lightNumPad(0);
                                this.annunciators.cdu_insert = false;

                                //Update the WPT or POS with the Data Frame Content
                                switch (this.dataSelector) {
                                    case 3: //POS
                                        let lat = this.contentToDeg(this.inputLeftFrame, this.inputLeftFrameDirection);
                                        let long = this.contentToDeg(this.inputRightFrame, this.inputRightFrameDirection)
                                        //Sanity check the Lat and Long are valid    
                                        let error = (
                                            (lat > 90 || lat < -90) ||
                                            (long > 180 || long < -180)
                                        );

                                        if (error) {
                                            this.annunciators.cdu_alert = error;
                                            //action code 04
                                            //malfunction code 41
                                            this.actionCode = `04`;
                                            this.malfunctionCode = `41`;
                                        }

                                        this.currentPosition.lat = lat;
                                        this.currentPosition.long = long;
                                        // if(this.debugMode){
                                        //     console.log(`POS INSERT`, this.currentPosition.lat, this.currentPosition.long);
                                        // }

                                        //If Mode Select in Align, update the initial pos and clear the flag
                                        if (this.modeSelect == 2) {
                                            //Update the Initial Position
                                            this.initialPos.lat = this.currentPosition.lat;
                                            this.initialPos.long = this.currentPosition.long;

                                            //Clear the init flag
                                            this.initPosZero = false;
                                        }
                                        break;
                                    case 4: //WPT
                                        this.flightPlan[this.displayWPT].lat = this.contentToDeg(this.inputLeftFrame, this.inputLeftFrameDirection);
                                        this.flightPlan[this.displayWPT].long = this.contentToDeg(this.inputRightFrame, this.inputRightFrameDirection);
                                        break;
                                }

                                //Clear the input frame.
                                this.inputLeftFrame = [0, 0, 0, 0, 0];
                                this.inputRightFrame = [0, 0, 0, 0, 0, 0];
                                break;
                        }
                    }
                    //Else Ignore
                    break;

                /**
                 * WYPT CHG KEY
                 * 
                 * Pressing the WYPT CHG key allows the numbers in the FROM-TO display to be changed. 
                 * 
                 * If the INSERT key is pressed, the computer will use the navigation leg or DME station defined by the new numbers in all 
                 * navigation computations. 
                 * 
                 * If the INSERT key is not pressed, the computer will continue to use the original numbers in all navigation computations, 
                 * but distance/time information based on the new leg can be called up and read in the data displays.
                 * 
                */
                case "BR_INS_BUTTON_TK_CHG":
                    this.button.tk_chg = !this.button.tk_chg;
                    this.annunciators.cdu_tk_chg = this.button.tk_chg;
                    this.InputFrom=true;
                    this.InputFromFrame="_";
                    this.InputToFrame="_";
                    // if (this.debugMode) { console.log({ function: `BR_INS_BUTTON_TK_CHG`, wypt_chg: this.button.tk_chg }); }
                    break;
                case "BR_INS_KNOB_WPT_PLUS":
                    this.displayWPT = Math.round(SimVar.GetSimVarValue("L:BR_INS_KNOB_WPT", "number")/36);
                    //Only activate when WYPT_CHG pressed AND INSERT not yet pressed
                    // if (this.button.tk_chg && (this.button.insertState == 0)) {
                        // this.displayWPT = (this.displayWPT == 9) ? 1 : (this.displayWPT + 1);
                    // }
                    // if (this.debugMode) { console.log({ function: `BR_INS_KNOB_WPT_PLUS`, displayWPT: this.displayWPT }); }
                    break;
                case "BR_INS_KNOB_WPT_MINUS":
                    this.displayWPT = Math.round(SimVar.GetSimVarValue("L:BR_INS_KNOB_WPT", "number")/36);
                    //Only activate when WYPT_CHG pressed AND INSERT not yet pressed
                    // if (this.button.tk_chg && (this.button.insertState == 0)) {
                        // this.displayWPT = (this.displayWPT == 1) ? 9 : (this.displayWPT - 1);
                    // }
                    // if (this.debugMode) { console.log({ function: `BR_INS_KNOB_WPT_PLUS`, displayWPT: this.displayWPT }); }
                    break;


                case "BR_INS_BUTTON_ALERT": this.annunciators.cdu_alert = false; break; //Clears the Alert
                case "BR_INS_BUTTON_WARN": this.annunciators.cdu_warn = !this.button.warn; break;    //Clears the Warning

                case "BR_INS_BUTTON_1": this.doInput(1); break;
                case "BR_INS_BUTTON_2N": this.doInput(2); break;
                case "BR_INS_BUTTON_3": this.doInput(3); break;
                case "BR_INS_BUTTON_4W": this.doInput(4); break;
                case "BR_INS_BUTTON_5": this.doInput(5); break;
                case "BR_INS_BUTTON_6E": this.doInput(6); break;
                case "BR_INS_BUTTON_7": this.doInput(7); break;
                case "BR_INS_BUTTON_8S": this.doInput(8); break;
                case "BR_INS_BUTTON_9": this.doInput(9); break;
                case "BR_INS_BUTTON_0_DTK": this.doInput(0); break;
                case "BR_INS_BUTTON_REMOTE":
                    this.doInput(7777);
                    break;
                case "BR_INS_BUTTON_HOLD":
                    this.button.hold = !this.button.hold
                    this.doInput(8888);
                    break;
                case "BR_INS_BUTTON_CLEAR": this.doInput(9999); break;


            };
        }
    }

    Update() {
        super.Update(); //needed
        //Initialise all our variables  
        this.prevMode = this.modeSelect;
        this.prevDataSel = this.dataSelector;

        this.modeSelect = SimVar.GetSimVarValue("L:BR_INS_KNOB_MODE_SELECTOR", "number");
        this.dataSelector = SimVar.GetSimVarValue("L:BR_INS_KNOB_DATA_SELECTOR", "number");
        this.switchAutoMan = SimVar.GetSimVarValue("L:BR_INS_KNOB_AUTOMAN", "number");

        if (this.isElectricityAvailable() && this.modeSelect > 0) {

            // if (this.debugMode) {
            //     console.log({ function: `Update`, 
            //         modeSelect: this.modeSelect,
            //         dataSelector: this.dataSelector,
            //         switchAutoMan: this.switchAutoMan,
            //         prevMode: this.prevMode
            //      });
            // }

            //If the Data or Mode Selectors have changed, reset the Alert Status;
            if (this.modeSelect != this.prevMode || this.dataSelector != this.prevDataSel) {
                //Reset the Alert Status, as no current alert for the new function
                this.annunciators.cdu_alert = false;
                this.actionCode = `00`;
                this.malfunctionCode = `00`;

                //Reset the Insert Button
                this.button.insertState = 0;
                this.annunciators.cdu_insert = false;

                this.button.insertState = 0;
                this.inputFrame = 'left';
                //Clear the numpad
                this.lightNumPad(0);
            }

            this.modeChangeUpdate();

            // If the Mode Select is not OFF or on Attr, turn the CDU on
            if ((this.modeSelect > 0) && (this.modeSelect < 4)) {

                //If the HOLD button is not pressed, update the current position
                if (!this.button.hold) {
                    //Update the current position
                    this.updateCurrentPOS();
                }

                // Also check for instrument being set to Stby or Nav ??

                // this.toFrom.style.visibility = 'visible';
                this.setElementVisibility(this.toFrom, 1);

                //Update the Brightness value for the displays
                this.brightnessKnob = (Math.max(10 - SimVar.GetSimVarValue("L:BR_INS_KNOB_DIM", "number"), this.minBrightness) * (100 / 9));
                this.updateBrightness(this.brightnessKnob);

                //If the AUTOMAN switch is in the REMOTE position, Or the REMOTE button is pressed, OR the flight plan is currently loading, it overrides all other input.
                if ((this.switchAutoMan > 0) && (!this.button.remote)) {
                    //Calculate all of the variables
                    this.calculateFlightVars();

                    this.dataKnobChange()
                };

                //Process the Auto-Man switch.
                this.AUTO_MAN(this.switchAutoMan);
            }

            //ATT -The ATT (attitude) position is used toprovide only INS attitude signals. 
            // This position-shuts down the computer so that navigation and steering signals are not provided. 
            // The C/DU is also shut down and only the BAT and WARN lamps are operative. 
            if (this.modeSelect == 4) {
                //Turn OFF the CDU. For realism all position data should be lost and error codes should be set
                // this.setElementVisibility(this.toFrom, 0);
                this.updateBrightness(0);
            }

            //Check conditions for warn annunciators
            // Mode Selector Unit
            // The BAT (battery) lamp lights only when the INS has 42, automatically shut down due to a low battery unit YT voltage. The INS will automatically shut down before the battery unit is completely discharged. A shutdown due to low battery unit voltage can only occur while the INS is operating on battery unit power.
            // The READY NAV (ready to navigate) lamp lights a when the desired alignment status of the INS is attained. When alignment is accomplished with the as mode selector at ALIGN, the READY NAV lamp remains lighted until NAV is selected. 
            // The READY NAV lamp lights momentarily when alignment is accomplished with the mode selector at NAV.

            // C/DU
            // The ALERT lamp lights amber two minutes before reaching a waypoint during flight. The light goes out when the INS automatically switches to the next navigation leg.
            //The ALERT indicator will flash with the AUTO-MAN switch in the AUTD position provided the flight leg is less than 25. 6 sec and the aircraft has flown past the TO waypoint.
            // The BAT lamp lights amber when the INS is operating on battery power.


            //What happens when Stby is Selected?
            //What happens when Nav is selected?

            //Update SimVars
            this.updateSimVars();



        } else {
            //If there is no electricity available, blank the displays
            this.updateBrightness(0);
        }



    }

    //INS_KNOB_MODE_SELECTOR
    //Off, Standby, Align, Nav, Att Ref
    modeChangeUpdate() {
        //Go through any Mode Select functions
        switch (this.modeSelect) {
            case 1: //During Standby, the mode number is 9.
                this.insModeStatus = 9;
                this.navStatus = this.insModeStatus;
                break;
            case 2: //Align
                // if(this.debugMode){
                //     console.log({function:`Mode Select`, mode:`align`, alignStart: this.alignStart});
                // }
                if (this.alignStart == false) {
                    //Initialise the Align mode
                    this.alignStart = true;
                    this.alignModeStart = Date.now();
                }
                this.doAlign();
                break;
            case 3: //Nav
                if (this.insModeStatus < 5) { this.navStatus = 1; }
                //in Nav mode the piNumber is called the AI number or the Alignment Index and is 3T where T = Time in Nav in hours
                //with a maximum value of 9
                this.piNumber = 0;

                //in Nav mode the alignCode is the INS operating mode with a max value of 5 and decreases towards 0.
                // 4 = DME updating
                // 0, 2, 3, or 5 = inertial operation with retained updates unless update eradication has been performed--see figure 210
                this.alignCode = 0;

                //If we have moved to Nav and NOT inserted an initial pos, clear the flag so the coordinates are updated in next cycle
                if (this.initPosZero) {
                    //Clear the init flag
                    this.initPosZero = false;
                }

                break;
            case 4: //ATT REF
                //TODO
                break;

        }
    }

    /**
     * @description Calculate all of the flight variables needed for navigation
     */
    calculateFlightVars() {
        //Get current ground speed
        // this.groundSpeed = Math.round(SimVar.GetSimVarValue("A:GPS GROUND SPEED", "knots"));
        this.groundSpeed = Math.round(SimVar.GetSimVarValue("A:SURFACE RELATIVE GROUND SPEED", "knots"));
        this.tas = Math.round(SimVar.GetSimVarValue("A:AIRSPEED TRUE", "knots"));

        //Get Wind
        this.windSpeed = SimVar.GetSimVarValue("A:AMBIENT WIND VELOCITY", "knots");
        this.windDirection = SimVar.GetSimVarValue("A:AMBIENT WIND DIRECTION", "degrees");

        //If less than 75kn use True Heading, otherwise Track Angle
        this.trueHeading = SimVar.GetSimVarValue("A:PLANE HEADING DEGREES TRUE", "degree");
        this.gpsGroundTrackTrue = SimVar.GetSimVarValue("A:GPS GROUND TRUE TRACK", "degree"); //There is no Non-GPS call for this

        this.groundTrackAngle = (this.groundSpeed < 75) ? this.trueHeading : this.gpsGroundTrackTrue;

        this.currentHeading = SimVar.GetSimVarValue("A:PLANE HEADING DEGREES GYRO", "degree");
        this.magvar = SimVar.GetSimVarValue("A:MAGVAR", "degree");
        

        
        // if (this.debugMode) {
        //     console.log({ function: `calculateFlightVars`, 
        //         trueHeading: this.trueHeading.toFixed(2),
        //         gpsGroundTrackTrue: this.gpsGroundTrackTrue.toFixed(2),
        //         groundTrackAngle: this.groundTrackAngle.toFixed(2),
        //         currentHeading: this.currentHeading.toFixed(2)
        //      });
        // }

        this.dsrtk = (this.flightPlan.length > 1) ? this.calculateDSRTK(
                this.currentPosition,
                this.flightPlan[this.wptTo]
            ) :
            this.trueHeading;
        
        SimVar.SetSimVarValue("L:CIVA_DSRTK", "degrees", this.dsrtk);
        this.driftAngle = (this.dsrtk - this.trueHeading + 360) % 360
        if (this.driftAngle  > 180) {
            // turn left (counter-clockwise)
            this.driftAngle  = 360 - this.driftAngle;
            this.driftDirection = 'L';
            
        } else {
            this.driftDirection = 'R';
        }
        // if(this.debugMode){
        //     console.log({ function: `HDG_DA`, trueHeading:Math.round(trueHeading), driftAngle:Math.round(driftAngle) });
        // }

        this.xtkDistance = (this.flightPlan.length > 1) ?
            calculateXTK(
                roundToFourDecimals(this.flightPlan[this.wptFrom].lat), 
                roundToFourDecimals(this.flightPlan[this.wptFrom].long),
                roundToFourDecimals(this.flightPlan[this.wptTo].lat), 
                roundToFourDecimals(this.flightPlan[this.wptTo].long),
                roundToFourDecimals(this.currentPosition.lat), 
                roundToFourDecimals(this.currentPosition.long),
            ) :
            0;
        SimVar.SetSimVarValue("L:CIVA_XTK", "nmile", -this.xtkDistance);
        // signed: left = negative, right = positive
        this.xtkDirection = 'R';
        if (this.xtkDistance < 0) {
            this.xtkDirection = 'L';

            //Remove the sign from xtkDistance if negative.
            this.xtkDistance = 0 - this.xtkDistance;
        }

        this.tkeAngle = this.groundTrackAngle - this.dsrtk;
        this.tkeDirection = 'L';
        if (this.tkeAngle < 0) {
            this.tkeDirection = 'R';

            //Remove the sign from tkeAngle if negative.
            this.tkeAngle = 0 - this.tkeAngle;
        }

        this.distancetoWPT = (this.flightPlan.length > 1) ? greatCircleDistance(
            roundToFourDecimals(this.currentPosition.lat),
            roundToFourDecimals(this.currentPosition.long),
            roundToFourDecimals(this.flightPlan[this.wptTo].lat),
            roundToFourDecimals(this.flightPlan[this.wptTo].long)
        ) :
            9999;
        this.distancetoWPT = (this.distancetoWPT >= 9999) ? 9999 : this.distancetoWPT;
        SimVar.SetSimVarValue("L:CIVA_WPT_DIST", "nmile", Math.round(this.distancetoWPT));
        this.timeToWPT = (this.distancetoWPT / this.groundSpeed) * 60; //time in mins
        this.timeToWPT = (this.timeToWPT > 999.9) ? 999.9 : this.timeToWPT;
        this.timeToWPT = (this.groundSpeed < 10) ? 999.9 : this.timeToWPT;

        // if (this.debugMode) {
        //     console.log({ function: `calculateFlightVars`, 
        //         navWPTIndex: this.navWPTIndex,
        //         distancetoWPT: this.distancetoWPT,
        //         timeToWPT: this.timeToWPT
        //      });
        // }

    }

    //INS_KNOB_DATA_SELECTOR
    //"TK-GS","HDG-DA","XTK-TKE","POS","WPT","DIST/TIME","WIND","DSR_TRK_STS","TEST"
    dataKnobChange() {
        //What happens all the time?

        diffAndSetText(this.toFrom, '00');

        if (this.dataSelector < 8) {
            this.TEST(false);
        }

        switch (this.dataSelector) {
            case 0: //TK-GS
                this.TK_GS();
                break;
            case 1: //HDG-DA
                this.HDG_DA();
                break;
            case 2: //XTK-TKE
                this.XTK_TKE();
                break;
            case 3: //POS
                this.POS();
                break;
            case 4: //WPT
                this.WPT();
                break;
            case 5: //DIST/TIME
                this.DIST_TIME();
                break;
            case 6: //WIND
                this.WIND();
                break;
            case 7: //DSR_TRK_STS
                this.DSRTK_STS();
                break;
            case 8:
                this.TEST(true);
                break;
            default:

        }

    }

    updateSimVars() {
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_CDU_ALERT", "number", (this.annunciators.cdu_alert) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_CDU_BATT", "number", (this.annunciators.cdu_batt) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_CDU_WARN", "number", (this.annunciators.cdu_warn) ? 1 : 0);

        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_READYNAV", "number", (this.annunciators.msu_batt) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_ReadyNav", "number", (this.annunciators.msu_readyNav) ? 1 : 0);

        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_TK_CHG", "number", (this.annunciators.cdu_tk_chg) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_INSERT", "number", (this.annunciators.cdu_insert) ? 1 : 0);

        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_1", "number", (this.annunciators.cdu_1) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_2", "number", (this.annunciators.cdu_2) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_3", "number", (this.annunciators.cdu_3) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_4", "number", (this.annunciators.cdu_4) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_5", "number", (this.annunciators.cdu_5) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_6", "number", (this.annunciators.cdu_6) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_7", "number", (this.annunciators.cdu_7) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_8", "number", (this.annunciators.cdu_8) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_9", "number", (this.annunciators.cdu_9) ? 1 : 0);
        SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_0", "number", (this.annunciators.cdu_0) ? 1 : 0);
    }

    /**
     * @description Update the aircrafts calculated current Lat, Long position.
     */
    updateCurrentPOS() {
        //Only update if in "Nav" mode AND initial pos is NOT 0,0
        // if (this.debugMode) {
        //     console.log({
        //         function: `updateCurrentPOS`,
        //         initPosZero: this.initPosZero,
        //         modeSelect: this.modeSelect
        //     });
        // }

        if ((this.modeSelect > 2) && !this.initPosZero) {
            //Update our internal var from the GPS Position data
            this.currentPosition = {
                "ident":"CurPos",
                "lat": roundToFourDecimals(SimVar.GetSimVarValue("A:GPS POSITION LAT", "degrees")),
                "long": roundToFourDecimals(SimVar.GetSimVarValue("A:GPS POSITION LON", "degrees")),
            }
            this.flightPlan[0] = this.currentPosition;

            //Update the LVar
            SimVar.SetSimVarValue("L:BR_INS_CURRENT_POS_LAT", "number", this.currentPosition.lat);
            SimVar.SetSimVarValue("L:BR_INS_CURRENT_POS_LONG", "number", this.currentPosition.long);
        }


    }

    /**
     * @description 
     * @param {int} number 0-9 = numpad, 8888 = HOLD button, 9999 = Clear Button
     */
    doInput(number) {
        //If the REMOTE button was pushed to active, it overrides everything!
        if (number == 7777) {
            this.button.remote = (SimVar.GetSimVarValue("L:BR_INS_BUTTON_REMOTE", "number") == 1) ? true : false;
            // if (this.debugMode) {
            //     console.log({ function: `doInput`, number: number, fltplnld: this.flightPlanLoading, remote: this.button.remote, remote_lock: this.button.remote_lock });
            // }

            //If button is pressed to active, it is not locked and flightplan is not being loaded, lock it and load the flightplan data
            if ((this.button.remote) && (!this.button.remote_lock) && (!this.flightPlanLoading)) {
                this.button.remote_lock = true;
                SimVar.SetSimVarValue("L:BR_INS_BUTTON_REMOTE_LOCK", "number", (this.button.remote_lock) ? 1 : 0);

                // if (this.debugMode) {
                //     console.log({ function: `doInput loading`, number: number, fltplnld: this.flightPlanLoading, remote: this.button.remote, remote_lock: this.button.remote_lock });
                // }
                //Start the Load Flight Plan procedure
                this.loadFlightPlan()

                //Once the flight plan data is loaded, unlock the button
                this.button.remote_lock = false;
                SimVar.SetSimVarValue("L:BR_INS_BUTTON_REMOTE_LOCK", "number", (this.button.remote_lock) ? 1 : 0);
            }
            //if it is not locked and flightplan is not being loaded, ignore

            return
        }

        //Data Selector @ TEST and KeyPad 2 pressed
        if ( (this.dataSelector == 8) && (number==2) ){ 
            //Output the debug data as string
            console.log('\n');
            console.log( JSON.stringify( {msg:"##### START DEBUG OUTPUT #####", testOutput: this.testOutput}) );
            console.log( JSON.stringify({
                    msg: `Selectors: `,
                    modeSelect: this.modeSelect,
                    dataSelector: this.dataSelector,
                    switchAutoMan: this.switchAutoMan,
                    insModeStatus: this.insModeStatus
                })
            );
            console.log( JSON.stringify({ msg: `-----------------------------------------------------` }));
            this.debug_output_buttons_annunc('string');
            this.debug_output_flightplan('string');
            console.log( JSON.stringify({msg:"##### END DEBUG OUTPUT #####", testOutput: this.testOutput}) );

            console.log('\n');
            return
        }

        //only process if the insert button is active.
        // if(this.debugMode){
        //     console.log({ msg: `doInput`, number });
        // }
        if(this.button.tk_chg) {
            if(this.InputFrom){
                this.InputFromFrame=`${number}`;
                this.InputFrom=false;
            }
            else{
                this.InputToFrame=`${number}`;
                this.annunciators.cdu_insert = true;
            }
            return
        }
        if (this.button.insertState > 0) {
            switch (this.dataSelector) {
                case 0: //TK-GS
                    break;
                case 1: //HDG-DA
                    break;
                case 2: //XTK-TKE
                    break;
                case 3: //POS pass the input to the correct data frame
                    switch (number) {
                        case 8888:
                            this.button.hold = !this.button.hold;
                            break;
                        case 9999:
                            //Reset the input
                            switch (this.button.insertState) {
                                case 1: //Left Frame
                                    this.inputLeftFrame = [0, 0, 0, 0, 0];
                                    break;
                                case 2: //Right Frame
                                    this.inputRightFrame = [0, 0, 0, 0, 0, 0];
                                    break;
                            }
                            break;
                        default:
                            if (this.inputFrame == 'left') {
                                //If this is the first character input it MUST be 2(N) or 8(S)
                                if ((this.inputDirection == 0)) {
                                    if ((number == 2) || (number == 8)) {
                                        this.inputLeftFrameDirection = (number == 2) ? 'N' : 'S';
                                        this.inputDirection = 1;
                                        this.lightNumPad(1);
                                    }
                                    //Ignore all other input until a direction is entered

                                } else {
                                    this.inputLeftFrame.shift();//remove the first item
                                    this.inputLeftFrame.push(number); //add the new input at the end
                                }
                            } else {
                                if ((this.inputDirection == 1)) {
                                    if ((number == 4) || (number == 6)) {
                                        this.inputRightFrameDirection = (number == 4) ? 'W' : 'E';
                                        this.inputDirection = 0;
                                        this.lightNumPad(1);
                                    }
                                    //Ignore all other input until a direction is entered                              
                                } else {
                                    this.inputRightFrame.shift();//remove the first item
                                    this.inputRightFrame.push(number); //add the new input at the end
                                }
                            }

                    }
                    // if(this.debugMode){
                    //     ({ msg: `doInput POS`, number, inputFrame: this.inputFrame, left: this.inputLeftFrame, right: this.inputRightFrame });
                    // }
                    break;
                case 4: //WPT pass the input to the correct data frame
                    switch (number) {
                        case 8888:
                            this.button.hold = !this.button.hold;
                            break;
                        case 9999:
                            //Reset the input
                            this.inputFrame = 'left'
                            this.button.insertState = 0;
                            this.button.clear = !this.button.clear;
                            break;
                        default:
                            if (this.inputFrame == 'left') {
                                //If this is the first character input it MUST be 2(N) or 8(S)
                                if ((this.inputDirection == 0)) {
                                    if ((number == 2) || (number == 8)) {
                                        this.inputLeftFrameDirection = (number == 2) ? 'N' : 'S';
                                        this.inputDirection = 1;
                                        this.lightNumPad(1);
                                    }
                                    //Ignore all other input until a direction is entered

                                } else {
                                    this.inputLeftFrame.shift();//remove the first item
                                    this.inputLeftFrame.push(number); //add the new input at the end
                                }
                            } else {
                                if ((this.inputDirection == 1)) {
                                    if ((number == 4) || (number == 6)) {
                                        this.inputRightFrameDirection = (number == 4) ? 'W' : 'E';
                                        this.inputDirection = 0;
                                        this.lightNumPad(1);
                                    }
                                    //Ignore all other input until a direction is entered                              
                                } else {
                                    this.inputRightFrame.shift();//remove the first item
                                    this.inputRightFrame.push(number); //add the new input at the end
                                }
                            }

                    }
                    // if(this.debugMode){
                    //     console.log({ msg: `doInput WPT`, number, inputFrame: this.inputFrame, left: this.inputLeftFrame, right: this.inputRightFrame });
                    // }
                    break;

                    break;
                case 5: //DIST/TIME
                    break;
                case 6: //WIND
                    break;
                case 7: //DSR_TRK_STS
                    break;
                case 8:
                    break;



            }
        }
    }

    lightNumPad(state) {
        this.annunciators.cdu_1 = state;
        this.annunciators.cdu_2 = state;
        this.annunciators.cdu_3 = state;
        this.annunciators.cdu_4 = state;
        this.annunciators.cdu_5 = state;
        this.annunciators.cdu_6 = state;
        this.annunciators.cdu_7 = state;
        this.annunciators.cdu_8 = state;
        this.annunciators.cdu_9 = state;
        this.annunciators.cdu_0 = state;
    }

    // DATA SELECTOR MODES

    /**
     * TK/GS - Present track angle and ground speed are indicated in the data displays when the data selector is set to TK/GS. 
     * Present track angle is displayed from 0 to 359.9 degrees in the left-hand data display to the nearest tenth of a degree
     * with respect to true north. 
     * Ground speed is displayed from 0 to 2, 400 knots in theright-hand data display to the nearest knot. 
     * True heading is displayed in place of present track angle when ground speed is below 75 knots.
     * The INS indicates a malfunction if the displayed ground speed is 910 knots or greater.
     * 
     * Ground track angle (TK) is the clockwise angle from true north to an imaginary line on the earth's surface connecting 
     * successive points over which the airplane has flown (ground track).
     * 
     * Ground speed (GS) is the velocity of the airplane with respect to a point on the earth's surface. 
     */
    TK_GS() {
        //Hide the degree markers
        this.setElementVisibility(this.LeftFrameDeg, 0);
        this.setElementVisibility(this.RightFrameDeg, 0);

        let displayContent = { leftFrame: { content: '', direction: '' }, rightFrame: { content: '', direction: '' } };
        // if(this.debugMode){ console.log({ function: `TK_GS`, groundTrackAngle:this.groundTrackAngle, groundSpeed:this.groundSpeed }); }

        displayContent.leftFrame.content = Math.round(this.groundTrackAngle * 10) / 10;
        displayContent.rightFrame.content = this.groundSpeed;

        this.updateMainDisplay(displayContent);
        // let toFromContent = `${(this.navWPTIndex == 1) ? 9 : this.navWPTIndex - 1}${this.navWPTIndex}`
        // diffAndSetText(this.toFrom, toFromContent);
        if(this.button.tk_chg){
            diffAndSetText(this.toFrom, `${this.InputFromFrame}${this.InputToFrame}`);
        }
        else{
            diffAndSetText(this.toFrom, `${this.wptFrom}${this.wptTo}`);
        }

        //Check for ground speed >= 910
        this.annunciators.cdu_alert = (this.groundSpeed >= 910)
        if (this.annunciators.cdu_alert) {
            //We're supposed to set an error code
            // this.actionCode = `04`;
            // this.malfunctionCode = `41`;
        }
    }


    /**
     * HDG-DA
     * Airplane heading and drift angle are indicated in the data displays when the data selector is set to HDG/DA. Heading is displayed from
     * 0 to 359 Degrees in the left-hand data display to the nearest tenth of a degree with respect to truenorth. 
     * Drift angle is displayed from 0 to 180 degrees right or left of the airplane heading in the right-hand data display to the nearest degree.
     * The displayed drift angle is 0 degrees when ground speed is below 75 knots. 
     * The INS indicates a malfunction if the displayed drift angle is 45 degrees or greater.
     * 
     * True heading (HDG) is the clockwise angle from true north to the airplane center line.
     * 
     * Drift angle (DA) is the angle between the airplane center line and ground track or the angular dífference between true heading and 
     * ground track angle. Drift angle is right when ground track angle is greater than true heading and left when ground track angle is
     * less than true heading.
     */
    HDG_DA() {
        //Hide the degree markers
        this.setElementVisibility(this.LeftFrameDeg, 0);
        this.setElementVisibility(this.RightFrameDeg, 0);

        let displayContent = { leftFrame: { content: '', direction: '' }, rightFrame: { content: '', direction: '' } };

        displayContent.leftFrame.content = Math.round(this.trueHeading * 10) / 10;
        displayContent.rightFrame.content = (this.groundSpeed < 75) ? `0L` : `${Math.round(this.driftAngle)}${this.driftDirection}`;
        // if (this.debugMode) { console.log({ function: `HDG_DA`, trueHeading: displayContent.leftFrame.content, groundSpeed: displayContent.rightFrame.content }); }

        this.updateMainDisplay(displayContent);
        // let toFromContent = `${(this.navWPTIndex == 1) ? 9 : this.navWPTIndex - 1}${this.navWPTIndex}`
        // diffAndSetText(this.toFrom, toFromContent);
        if(this.button.tk_chg){
            diffAndSetText(this.toFrom, `${this.InputFromFrame}${this.InputToFrame}`);
        }
        else{
            diffAndSetText(this.toFrom, `${this.wptFrom}${this.wptTo}`);
        }

        //Check for Drift > 45
        this.annunciators.cdu_alert = (this.driftAngle > 45);
        if (this.annunciators.cdu_alert) {
            //We're supposed to set an error code
            // this.actionCode = `04`;
            // this.malfunctionCode = `41`;
        }
    }


    /**
     * XTK/TKE
     * Cross track distance and track angle error are indicated in the data displays when the data selector is set to XTK/TKE.
     * Cross track distance is displayed from 0 to 99.9 nautical miles right or left of the desired track in the left-hand data display
     * to the nearest tenth of a nautical mile. 
     * 
     * Track angle error is displayed from 0 to 180 degrees right or left of the desired track angle in the right-hand data display to 
     * the nearest degree. The angle between desired track angle and heading is displayed in place of track angle error when ground speed 
     * is below 75 knots
     * 
     * Cross track distance (XTK) is the shortest distance between the airplane's present position and the desired track. Cross track 
     * distance is left when present position is left of the desired track and right when present position is right of the desired track. 
     * Cross track deviation (XTK DEV) is another term used for cross track distance.
     * 
     * Track angle error (TKE) is the angle between the airplane's actual ground track and the desired ground track or the angular difference 
     * between ground track angle and desired track angle. 
     * Track angle error is left when the actual track angle is less than the desired track angle and right when the actual track angle is 
     * greater than the desired track angle.
     * 
     */
    XTK_TKE() {
        //Hide the degree markers
        this.setElementVisibility(this.LeftFrameDeg, 0);
        this.setElementVisibility(this.RightFrameDeg, 0);

        let displayContent = { leftFrame: { content: '', direction: '' }, rightFrame: { content: '', direction: '' } };


        displayContent.leftFrame.content = `${Math.round(this.xtkDistance * 10) / 10}${this.xtkDirection}`;
        displayContent.rightFrame.content = `${Math.round(this.tkeAngle)}${this.tkeDirection}`;

        // if (this.debugMode) { console.log({ function: `XTK_TKE`, xtkDistance: displayContent.leftFrame.content, tkeAngle: displayContent.rightFrame.content }); }

        this.updateMainDisplay(displayContent);
        // let toFromContent = `${(this.navWPTIndex == 1) ? 9 : this.navWPTIndex - 1}${this.navWPTIndex}`
        // diffAndSetText(this.toFrom, toFromContent);
        if(this.button.tk_chg){
            diffAndSetText(this.toFrom, `${this.InputFromFrame}${this.InputToFrame}`);
        }
        else{
            diffAndSetText(this.toFrom, `${this.wptFrom}${this.wptTo}`);
        }

        //Can an alert Status raise from XTK_TKE?
        this.annunciators.cdu_alert = false;
        if (this.annunciators.cdu_alert) {
            //We're supposed to set an error code
        }

    }

    /**
     * POS
     * Present position of the airplane is displayed in the data displays when the data selector is set to POS. Latitude is displayed in the 
     * left-hand data display and longitude is displayed in the right-hand data display. Both data displays indicate degrees and minutes to the 
     * nearest tenth of a minute. This position is also used in inserting present position coordinates during alignment and position updates.
     * 
     * The data displays, after INS turn on but before present position is inserted, will display the calculated position at the preceeding INS
     * shutdown when the data selector is at POS.
     * 
     * Present position (POS) is the actual latitude and longitude coordinates of the point on the earth's surface directly below the airplane
     * at any given instant.
     * 
     */
    POS() {
        this.setElementVisibility(this.LeftFrameDeg, 1);
        this.setElementVisibility(this.RightFrameDeg, 1);

        let displayContent = { leftFrame: { content: '0000.0', direction: 'N' }, rightFrame: { content: '00000.0', direction: 'E' } };

        //Set the ToFrom to `00`
        // diffAndSetText(this.toFrom, `00`);
        if(this.button.tk_chg){
            diffAndSetText(this.toFrom, `${this.InputFromFrame}${this.InputToFrame}`);
        }
        else{
            diffAndSetText(this.toFrom, `${this.wptFrom}${this.wptTo}`);
        }

        //If mode set to Align and Insert Button pressed, set currentPosition to input and display
        if ((this.button.insertState > 0) && (this.modeSelect == 2)) {

            displayContent.leftFrame.content = `${this.inputLeftFrame[0]}${this.inputLeftFrame[1]}${this.inputLeftFrame[2]}${this.inputLeftFrame[3]}.${this.inputLeftFrame[4]}`;
            displayContent.leftFrame.direction = this.inputLeftFrameDirection;
            displayContent.rightFrame.content = `${this.inputRightFrame[0]}${this.inputRightFrame[1]}${this.inputRightFrame[2]}${this.inputRightFrame[3]}${this.inputRightFrame[4]}.${this.inputRightFrame[5]}`;
            displayContent.rightFrame.direction = this.inputRightFrameDirection;

            // if(this.debugMode){ console.log({ function: `POS Input`, 
            //     leftContent:displayContent.leftFrame.content, leftDirection: this.inputLeftFrameDirection, 
            //     rightContent:displayContent.rightFrame.content, rightDirection: this.inputRightFrameDirection 
            // });}
            // if(this.debugMode){ console.log({ function: `POS Current`, lat:this.currentPosition.lat, long:this.currentPosition.long, initPosZero:this.initPosZero });}


        } else {
            //If not (Align && Insert Button) run this

            //The data displays, after INS turn on, but before present position is inserted, will display the calculated position at the preceeding INS shutdown when the data selector is at POS.

            let lat = this.convertDEGToDMS(this.currentPosition.lat, 'lat');
            let long = this.convertDEGToDMS(this.currentPosition.long, 'long');

            // if(this.debugMode){ console.log({ function: `POS`, lat: this.currentPosition.lat, long: this.currentPosition.long });}
            displayContent.leftFrame.content = this.formatDMS(lat, 'lat');
            displayContent.leftFrame.direction = lat.direction;
            displayContent.rightFrame.content = this.formatDMS(long, 'long');
            displayContent.rightFrame.direction = long.direction;

            //14826.5
            //-148.44166666666666

            // if(this.debugMode){ console.log({ 
            //     function: `POS Display`, 
            //     leftContent: displayContent.leftFrame.content, leftDirection: displayContent.leftFrame.direction,
            //     rightContent: displayContent.rightFrame.content, rightDirection: displayContent.rightFrame.direction
            // }); }
        }

        // if (this.debugMode) {
        //     console.log({
        //         function: `POS`,
        //         rightContent: `${displayContent.leftFrame.content} ${displayContent.leftFrame.direction}`,
        //         rightFrame: `${displayContent.rightFrame.content} ${displayContent.rightFrame.direction}`
        //     });
        // }

        this.updateMainDisplay(displayContent);


    }

    /**
     * WAY PT
     * The WAY PT position, in conjunction with the waypoint/DME selector, allows waypoint and DME station data to be inserted and displayed.
     * Prior to the first insertion after turn-on, the data displays will display 0's for all waypoints, but will display the last DME WP
     * station data which was inserted during the previous flight. The WAY PT position is also used to display inertial present position when
     * HOLD is illuminated. 
     * 
     * Latitude and longitude are loaded and displayed in degrees and minutes to the nearest tenth of a minute. 
     * 
     * DME altitude is in feet and is rounded off to the nearest thousand feet. The range is from sea level (0)to 15, 000 feet. 
     * DME station frequency ranges from 108.00 to 135.95 MHz and is displayed in the format XX°XX.X. For example, a frequency of 
     * 117.50 MHz is displayed as 11°75.0.
     */
    WPT() {

        this.setElementVisibility(this.LeftFrameDeg, 1);
        this.setElementVisibility(this.RightFrameDeg, 1);

        let displayContent = { leftFrame: { content: '', direction: '' }, rightFrame: { content: '', direction: '' } };
        if (this.button.insertState > 0) {
            displayContent.leftFrame.content = `${this.inputLeftFrame[0]}${this.inputLeftFrame[1]}${this.inputLeftFrame[2]}${this.inputLeftFrame[3]}.${this.inputLeftFrame[4]}`;
            displayContent.leftFrame.direction = this.inputLeftFrameDirection;
            displayContent.rightFrame.content = `${this.inputRightFrame[0]}${this.inputRightFrame[1]}${this.inputRightFrame[2]}${this.inputRightFrame[3]}${this.inputRightFrame[4]}.${this.inputRightFrame[5]}`;
            displayContent.rightFrame.direction = this.inputRightFrameDirection;


        } else {
            let wptLat = this.convertDEGToDMS((this.flightPlan.length > 1) ? this.flightPlan[this.displayWPT].lat : 0, 'lat');
            let wptLong = this.convertDEGToDMS((this.flightPlan.length > 1) ? this.flightPlan[this.displayWPT].long : 0, 'long');

            displayContent.leftFrame.content = this.formatDMS(wptLat, 'lat');
            displayContent.leftFrame.direction = wptLat.direction;
            displayContent.rightFrame.content = this.formatDMS(wptLong, 'long');
            displayContent.rightFrame.direction = wptLong.direction;

        }

        // if (this.debugMode) {
        //     console.log({
        //         function: `WPT`,
        //         toFromContent: `0${this.displayWPT}`,
        //         tk_chg: this.button.tk_chg,
        //         rightContent: `${displayContent.leftFrame.content} ${displayContent.leftFrame.direction}`,
        //         rightFrame: `${displayContent.rightFrame.content} ${displayContent.rightFrame.direction}`
        //     });
        // }

        // Process the selected Display mode
        this.updateMainDisplay(displayContent);

        // Update the ToFrom Display
        // diffAndSetText( this.toFrom, this.navWPTIndex.toString().padStart(2, '0') );
        // let toFromContent = (this.button.tk_chg)?`0${this.displayWPT}`:`${this.wptFrom}${this.wptTo}`;
        if(this.button.tk_chg){
            diffAndSetText(this.toFrom, `${this.InputFromFrame}${this.InputToFrame}`);
        }
        else{
            diffAndSetText(this.toFrom, `${this.wptFrom}${this.wptTo}`);
        }


    }

    /**
     * DIST/TIME
     * Either the distance to any DME station or the distance and time to any waypoint or between any two waypoints can be displayed
     * using the DIS/TIME position. The time is based on the present ground speed. The selection of a DME station for a distance display blanks 
     * the time display. 
     * 
     * Distance is displayed from 0 to 9999 nautical miles in the left-hand data display to the nearest nmi.
     * The displayed value of time is set to the maximum value (999.9 minutes) when ground speed is below 10 knots
     * 
     * Distance (DIS) is the great circle distance between present position and a waypoint or the calculated great circle distance 
     * (not slant range) from present position to the DME station designated by the waypoint DME selector (thumbwheel from present switch).
     * 
     * Time (TIME) is the time in minutes to fly the great circle course from present position to the next waypoint at the present ground speed.
     */
    DIST_TIME() {
        //Hide the degree markers
        this.setElementVisibility(this.LeftFrameDeg, 0);
        this.setElementVisibility(this.RightFrameDeg, 0);

        let displayContent = { leftFrame: { content: '', direction: '' }, rightFrame: { content: '', direction: '' } };

        //If the initial position has not been set yet, set error true and dist to 9999.
        this.annunciators.cdu_alert = (this.initPosZero);
        if (this.annunciators.cdu_alert) {
            this.distancetoWPT = 9999;
            //We're supposed to set an error code
            // this.actionCode = `04`;
            // this.malfunctionCode = `41`;
        }

        displayContent.leftFrame.content = `${this.distancetoWPT.toFixed(1)}`;
        displayContent.rightFrame.content = `${this.timeToWPT.toFixed(1)}`;
        // if (this.debugMode) {
        //     console.log({
        //         function: `DIST_TIME`,
        //         rightContent: `${displayContent.leftFrame.content} ${displayContent.leftFrame.direction}`,
        //         rightFrame: `${displayContent.rightFrame.content} ${displayContent.rightFrame.direction}`
        //     });
        // }

        // Process the selected Display mode
        this.updateMainDisplay(displayContent);
        // diffAndSetText(this.toFrom, `0${this.displayWPT}`);
        if(this.button.tk_chg){
            diffAndSetText(this.toFrom, `${this.InputFromFrame}${this.InputToFrame}`);
        }
        else{
            diffAndSetText(this.toFrom, `${this.wptFrom}${this.wptTo}`);
        }
    }

    /**
     * WIND - Wind direction and speed are indicated in the data displays when true airspeed is larger than the lower stop setting of the
     * Air Data Set and thedata selector is set to WIND. 
     * Wind direction is displayed from 0 to 359 degrees in the left-hand data display to the nearest degree. 
     * Wind speed is displayed from 0 to 606 knots in the right-hand data display to the nearest knot. 
     * Both wind direction and wind speed are indicated at 0 when airspeed is at the lower stop setting of the Air Data Set. 
     * An airspeed signal exceeding 606 knots or a malfunction warning from the central air data computer also causes both displays to indicate 0.
     * 
     * Wind speed (WS) is the velocity of the wind with respect to a point on the earth's surface.
     * 
     * Wind direction (WD) is the clockwise angle from true north to the wind velocity vector.
     */
    WIND() {
        //Hide the degree markers
        this.setElementVisibility(this.LeftFrameDeg, 0);
        this.setElementVisibility(this.RightFrameDeg, 0);

        let displayContent = { leftFrame: { content: '', direction: '' }, rightFrame: { content: '', direction: '' } };

        displayContent.leftFrame.content = `${Math.floor(this.windDirection)}`;
        displayContent.rightFrame.content = `${Math.floor(this.windSpeed)}`;

        // Process the selected Display mode
        this.updateMainDisplay(displayContent);
        // if (this.debugMode) {
        //     console.log({ function: `DSRTK_STS`, windDirection: displayContent.leftFrame.content, windSpeed: displayContent.rightFrame.content });
        // }

        // diffAndSetText(this.toFrom, '00');
        if(this.button.tk_chg){
            diffAndSetText(this.toFrom, `${this.InputFromFrame}${this.InputToFrame}`);
        }
        else{
            diffAndSetText(this.toFrom, `${this.wptFrom}${this.wptTo}`);
        }

        this.annunciators.cdu_alert = (this.windSpeed > 606);
        if (this.annunciators.cdu_alert) {
            //We're supposed to set an error code
            // this.actionCode = `04`;
            // this.malfunctionCode = `41`;
        }

    }

    /**
    * DSRTK
    * 
    * Desired track angle (DSRTK) is the clockwise angle from true north to an imaginary line on the earth's surface connecting successive 
    * points over which flight is desired (desired track). This line describes the great circle course between two successive waypoints and it 
    * is further defined by the intersection of a plane and the earth's surface when the plane passes through the two successive waypoints and 
    * the center of the earth.
    * 
    * The status of the INS can also be identified by a series of computer mode numbers which appear in the 5th digit of the right-hand data 
    * display when the data selector is set to DSRTK/STS.
    * 
    * During Standby, the mode number is 9. As the INS enters Align, the mode number goes to 8 and decreases toward 0 as successive stages of the 
    * alignment process are completed.
    */
    DSRTK_STS() {
        //Hide the degree markers
        this.setElementVisibility(this.LeftFrameDeg, 0);
        this.setElementVisibility(this.RightFrameDeg, 0);

        //The status of the INS can also be identified by a series of computer mode numbers which appear in the 5th digit of the right-hand data display when the data selector is set to DSRTK/STS.

        //DSR TRK/STS: Desired track angle to the nearest degree is displayed in the left-hand data display.
        //will show a partial program P/N as a program identifier until the present position has been loaded.
        let leftContent = ``;
        let rightContent = ``;

        //Configure the Left Frame Content
        switch (this.modeSelect) {
            case 3: //Nav
                leftContent = this.dsrtk.toFixed(0); //Desired track angle to the nearest degree is displayed in the left-hand data display.
                break;
            case 4: //ATT REF
                leftContent = 'ATT REF'; //TODO
                break;
            default:
                leftContent = this.programIdentifierList[this.programIdentifier];
        }

        //Configure the Right Frame Content
        rightContent = `${this.navStatus}${this.actionCode}-${this.piNumber}${this.alignCode}`;
        //Press the TEST button and the malfunction code replaces the action code.

        // if (this.debugMode) { console.log({ function: `DSRTK_STS`, rightContent: rightContent, rawContent: this.navStatus }); }

        // let toFromContent = `${(this.navWPTIndex == 1) ? 9 : this.navWPTIndex - 1}${this.navWPTIndex}`
        // diffAndSetText(this.toFrom, toFromContent);
        if(this.button.tk_chg){
            diffAndSetText(this.toFrom, `${this.InputFromFrame}${this.InputToFrame}`);
        }
        else{
            diffAndSetText(this.toFrom, `${this.wptFrom}${this.wptTo}`);
        }
        this.updateMainDisplay({ leftFrame: { content: leftContent, direction: `` }, rightFrame: { content: rightContent, direction: `` } });

        //Reset the Test Output
        this.testOutput = false;
    }

    /**
     * (Left-hand and right-hand data displays indicate 88°88.8SN and 888°88.8E respectively.
     * FROM-TO display indicates 8 8. 
     * Following keys and lamps light: REMOTE, HOLD, INSERT, WY PT CHG, ALERT, BAT (on both C/DU and MSU), WARN, and READY NAV.)
     */
    TEST(testState) {
        // if (this.debugMode) { console.log(`Test State:${testState}`); }

        if (testState) {
            this.setElementVisibility(this.LeftFrameDeg, 1);
            this.setElementVisibility(this.RightFrameDeg, 1);

            let displayContent = { leftFrame: { content: '8888.8', direction: 'A' }, rightFrame: { content: '88888.8', direction: 'A' } }

            // Process the selected Display mode
            this.updateMainDisplay(displayContent);

            // Update the ToFrom Display
            diffAndSetText(this.toFrom, '88');

            SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_TEST", "Bool", 1);

            if (!this.testOutput) {
                console.log({msg:""});
                console.log({msg:"##### START DEBUG OUTPUT #####", testOutput: this.testOutput});
                console.log({
                    msg: `Selectors: `,
                    modeSelect: this.modeSelect,
                    dataSelector: this.dataSelector,
                    switchAutoMan: this.switchAutoMan,
                    insModeStatus: this.insModeStatus
                });
                console.log({ msg: `-----------------------------------------------------` });
                this.debug_output_buttons_annunc();
                this.debug_output_flightplan();

                this.testOutput = true;
                console.log({msg:"##### END DEBUG OUTPUT #####", testOutput: this.testOutput});
                console.log({msg:""});
            }

        }
        else {

            SimVar.SetSimVarValue("L:BR_INS_ANNUNCIATOR_TEST", "Bool", 0);

        }
    }

    // END DATA SELECTOR MODES

    // OTHER BUTTONS

    /**
     * HOLD KEY
     * 
     * The HOLD key is used in conjunction with other C/DU controls to freeze displayed present position, to perform manual position
     * updates, and to display inertial present position.
     * 
     */
    HOLD() {

    }

    /**
     * WARN LAMP
     * 
     * The WARN lamp lights red when the INS detects an out of tolerance condition in theINS, an operator error, or an error in
     * the data received from an ADEU. Illumination of the WARN lamp can be caused by a continuous or intermittent condition. 
     * Intermittent out-of-tolerance conditions detected by the computer light the WARN lamp until it is reset by the TEST switch. 
     * 
     * If the WARN lamp is lighted by a continuous condition which does not degrade attitude operation, the WARN lamp goes out when
     * the mode selector is set to ATT
     */

    WARN() {

    }

    /**
     * AUTO-MAN SWITCH
     * 
     * The AUTO-MAN switch is used to select either automatic or manual navigation leg switching. 
     * 
     * In automatic, the computer switches from one leg to the next whenever the waypoint in the TO side of the FROM-TO display is reached.
     * 
     * In manual, the pilot must initiate the switch to the next leg manually.
     */
    AUTO_MAN(state) {
        //Only continue if the Flight Plan is NOT loading.
        // if (this.debugMode) { console.log({ msg: `AUTO_MAN`, state, flightPlanLoading:this.flightPlanLoading, remote_lock:this.button.remote_lock }); }

        if(state==0){ // REMOTE
            //Import the Flight Plan from the GPS
            if( (!this.flightPlanLoading) && (!this.button.remote_lock)) {
                this.flightPlanLoading = true
                this.button.remote_lock = true;
                SimVar.SetSimVarValue("C:fs9gps:FlightPlanWaypointIndex", "number", 0).then(()=>{
                    this.loadFlightPlan();
                });
                
            }
        }


        else{ // Auto/Manual
            this.flightPlanLoading = false;
            //If there is no FlightPlan data, default len of 1, do nothing
            // if (this.flightPlan.length == 1) {
            //     // if(this.debugMode){ console.log({msg: "AUTO_MAN Empty Flightplan"}) };
            //     return
            // }

            //Check distance and auto-man switch state, if both match switch to next wp
            let WptThreshold = Utils.Clamp(SimVar.GetSimVarValue("AIRSPEED TRUE", "knots")/100, 1.5, 20);
            if (state == 2 && this.distancetoWPT < WptThreshold) {
                //Change to next WP
                // this.navWPTIndex = (this.navWPTIndex < 9) ? this.navWPTIndex + 1 : 1;
                this.wptFrom = this.wptTo;

                if(this.wptTo >= 9) {
                    this.wptTo = 1;
                }
                else{
                    this.wptTo = this.wptTo + 1;
                }
                //Reset to WPT 1 if we reach the last waypoint

                //Recalculate the flight variables
                this.calculateFlightVars()
            }
            // if(this.debugMode){
            //     console.log({msg: "AUTO_MAN", navWPTIndex:this.navWPTIndex, distancetoWPT: this.distancetoWPT.toFixed(2), ident: this.flightPlan[this.navWPTIndex].ident});
            // }

            let apHeading = calculateAutopilotHeading({
                wp1Lat: this.flightPlan[this.navWPTIndex - 1].lat, 
                wp1Lon: this.flightPlan[this.navWPTIndex - 1].long,
                wp2Lat: this.flightPlan[this.navWPTIndex].lat, 
                wp2Lon: this.flightPlan[this.navWPTIndex].long,
                tas: this.tas,                // knots
                windSpeed: this.windSpeed,          // knots
                windDirFrom: this.windDirection,        // degrees (true)
            })
            let apHeadingMag = apHeading - this.magvar;

            let correctedHeading = apHeadingMag;

            //Default to the max intercept angle
            let interceptAngle = (this.driftAngle > this.maxIntercept)?this.maxIntercept:this.driftAngle ;
            
            //If the correctHeading is similar to desiredTrack, we don't need a steering angle.
            if(this.xtkDistance == 0){
                interceptAngle = 0;
            }
            
            //Apply the turning/intercept angle to the course so that we turn into it.
            // if (this.xtkDirection == 'L') {
            //     correctedHeading += interceptAngle; // Left of track → steer right
            // } else {
            //     correctedHeading -= interceptAngle; // Right of track → steer left
            // }
            if ((this.xtkDistance > 0.1) && (this.xtkDirection == 'L')) {
                correctedHeading = correctedHeading + interceptAngle; // Left of track → steer right
            } else if ((this.xtkDistance > 0.1) && (this.xtkDirection == 'R')) {
                correctedHeading = correctedHeading - interceptAngle; // Right of track → steer left
            }

            // if(this.debugMode){
            //     console.log({msg: "AUTO_MAN", driftAngle:this.driftAngle.toFixed(2), interceptAngle:interceptAngle.toFixed(2), xtkDirection:this.xtkDirection, xtkDistance:this.xtkDistance.toFixed(4) });
            //     console.log({msg: "AUTO_MAN", trueHeading:(this.trueHeading-this.magvar).toFixed(2), dsrtk: (this.dsrtk-this.magvar).toFixed(2), correctedHeading:correctedHeading.toFixed(2)});
            // }
            
            // SimVar.SetSimVarValue("A:AUTOPILOT HEADING LOCK DIR", "degrees", correctedHeading);
            // SimVar.SetSimVarValue("L:CIVA_HDG", "degrees", correctedHeading);
            

            //---------------------------------------

            let CustomHeading = this.dsrtk + (SimVar.GetSimVarValue("PLANE HEADING DEGREES MAGNETIC", "degrees")-SimVar.GetSimVarValue("GPS GROUND TRUE TRACK", "degrees")); //convert desired true track to mag heading
            let xtkThreshold = Utils.Clamp(SimVar.GetSimVarValue("AIRSPEED MACH", "mach") / 20, 0.02, 2);
            //if crosstrack exceeds limits
            interceptAngle = Utils.Clamp(((this.xtkDistance-xtkThreshold)*10)/(Utils.Clamp(SimVar.GetSimVarValue("AIRSPEED MACH", "mach"), 1, 15)), 0, 45);

            if ((this.xtkDistance > xtkThreshold) && (this.xtkDirection == 'L')) {
                CustomHeading = CustomHeading + interceptAngle; // Left of track → steer right
            } else if ((this.xtkDistance > xtkThreshold) && (this.xtkDirection == 'R')) {
                CustomHeading = CustomHeading - interceptAngle; // Right of track → steer left
            }

            SimVar.SetSimVarValue("L:CIVA_HDG", "degrees", CustomHeading);
            
            //----------------------------------------


            //The ALERT lamp lights amber two minutes before reaching a WP during flight
            this.annunciators.cdu_alert = (this.timeToWPT <= 2);
            if (this.annunciators.cdu_alert) {
                //We're supposed to set an error code
            }
        }
    }



    //The Nav mode can be entered any time after the mode number has reached 5.
    //As the INS enters Align, the mode number goes to 8 and decreases toward 0 as successive stages of the alignment process are completed.
    // The mode number will continue to decrease until either the Nav mode is entered or the mode number reaches  0.
    doAlign() {
        //FROM-TO display indicates 1 2
        diffAndSetText(this.toFrom, `12`);

        //INSERT key lights.

        const elapsedTime = Date.now() - this.alignModeStart;
        // if(this.debugMode){ console.log({ msg: `doAlign`, insModeStatus: this.insModeStatus }); }
        switch (this.insModeStatus) {
            case 9: this.insModeStatus = 8;
            case 8:
                //During mode 8, the INS platform is aligned to local horizontal, and the INS battery is tested. Attitude warnings are removed at the beginning of mode 8, but all other instrument flags controlled by the INS continue to indicate warning.
                // if(this.debugMode){ console.log({ msg: `getDsrTrkSts`, insModeStatus: this.insModeStatus, elapsed: `${elapsedTime / 1000}s` }); }

                //BAT lamp on C/DU will light for 12.8 seconds starting when computer mode 8 is entered.
                this.annunciators.cdu_batt = 1
                this.annunciators.msu_batt = 1

                // Update the ToFrom Display
                let toFromContent = `${(this.navWPTIndex == 1) ? 9 : this.navWPTIndex - 1}${this.navWPTIndex}`
                diffAndSetText(this.toFrom, toFromContent);

                if (elapsedTime > (12.8 * 1000)) {
                    this.annunciators.cdu_batt = 0
                    this.annunciators.msu_batt = 0
                }

                //The INS spends a minimum of 51 seconds in mode 8.
                if (elapsedTime > (51 * 1000)) {
                    //reset the alignModeStart time.
                    this.alignModeStart = Date.now();
                    this.insModeStatus = 7;
                }
                break;
            case 7:
                //Will not progress until Present Pos has been inserted
                this.insModeStatus = ((this.currentPosition.lat == 0) && (this.currentPosition.long == 0)) ? 7 : 6;
                break;
            case 6:
                //Assuming present position is loaded and the INS is allowed to progress to mode 6 shortly after it enters mode 7, the total time spent in the two modes will not exceed approximately 8.5 minutes.
                // if(this.debugMode){ console.log({ msg: `getDsrTrkSts`, insModeStatus: this.insModeStatus, elapsed: `${elapsedTime / 1000 / 60}mins` });}

                //8.5 * 60 * 1000
                if (elapsedTime > (1.0 * 60 * 1000)) {
                    //reset the alignModeStart time.
                    this.alignModeStart = Date.now();
                    this.insModeStatus = 5;
                }
                break;
            case 5:
                //Entry into mode 5 indicates that an adequate alignment of the INS platform has been achieved.
                //The Nav mode can now be entered by setting the mode selector to NAV.
                //The READY NAV lamp on the MSU will light when mode 5 is entered.
                this.annunciators.msu_readyNav = true;

                // if(this.debugMode){ console.log({ msg: `getDsrTrkSts`, insModeStatus: this.insModeStatus, elapsed: `${elapsedTime / 1000}s` });}
                if (elapsedTime > (0.5 * 60 * 1000)) {
                    //reset the alignModeStart time.
                    this.alignModeStart = Date.now();
                    this.insModeStatus -= 1;
                }
                break;
            // case 4-0
            default:
                // if(this.debugMode){ console.log({ msg: `getDsrTrkSts`, insModeStatus: this.insModeStatus, elapsed: `${elapsedTime / 1000 / 60}mins` });}
                if (elapsedTime > (3.4 * 60 * 1000)) {
                    //reset the alignModeStart time.
                    this.alignModeStart = Date.now();
                    this.insModeStatus -= 1;
                }
        }
        this.insModeStatus = clamp(this.insModeStatus, 0, 9)
        this.navStatus = (this.insModeStatus > 5) ? 0 : 1;
        this.piNumber = (this.modeSelect == 2) ? this.insModeStatus : 9;
        this.alignCode = (this.modeSelect == 2) ? 5 : 0;
    }

    /**
     * Calculates the Desired Track Angle (DSRTK) between two points.
     * @param {Object} start - Starting point with latitude and longitude.
     * @param {number} start.lat - Latitude of the starting point in decimal degrees.
     * @param {number} start.long - Longitude of the starting point in decimal degrees.
     * @param {Object} end - Ending point with latitude and longitude.
     * @param {number} end.lat - Latitude of the ending point in decimal degrees.
     * @param {number} end.long - Longitude of the ending point in decimal degrees.
     * @returns {number} Desired Track Angle (DSRTK) in degrees from true north.
     */
    calculateDSRTK(start, end) {
        // Convert degrees to radians
        const toRadians = (deg) => deg * (Math.PI / 180);
        const toDegrees = (rad) => rad * (180 / Math.PI);

        const lat1 = toRadians(start.lat);
        const lat2 = toRadians(end.lat);
        const deltaLong = toRadians(end.long - start.long);

        // Calculate the initial bearing
        const y = Math.sin(deltaLong) * Math.cos(lat2);
        const x = Math.cos(lat1) * Math.sin(lat2) - Math.sin(lat1) * Math.cos(lat2) * Math.cos(deltaLong);

        let DSRTK = toDegrees(Math.atan2(y, x));

        // Normalize the bearing to a compass heading (0° to 360°)
        DSRTK = (DSRTK + 360) % 360;

        return DSRTK;
    }


    /**
     * 
     * @param {Object} displayContent 
     * @param {Object} displayContent.leftFrame
     * @param {String} displayContent.leftFrame.content String to display in the Left Window
     * @param {String} displayContent.leftFrame.direction Either N or S
     * @param {Object} displayContent.rightFrame
     * @param {String} displayContent.rightFrame.content String to display in the Right Window
     * @param {String} displayContent.rightFrame.direction Either E or W
     */
    updateMainDisplay(displayContent) {
        // if(this.debugMode){ console.log({ function: `updateMainDisplay`, displayContent });}

        diffAndSetText(this.displayLeftFrame, displayContent.leftFrame.content);
        if (displayContent.leftFrame.direction != 'A') {
            this.setElementVisibility(this.LeftN, (displayContent.leftFrame.direction != 'N') ? 0 : 1);
            this.setElementVisibility(this.LeftS, (displayContent.leftFrame.direction != 'S') ? 0 : 1);
        }
        if (displayContent.leftFrame.direction == 'A') {
            this.setElementVisibility(this.LeftN, 1);
            this.setElementVisibility(this.LeftS, 1);
        }

        diffAndSetText(this.displayRightFrame, displayContent.rightFrame.content);
        if (displayContent.leftFrame.direction != 'A') {
            this.setElementVisibility(this.RightE, (displayContent.rightFrame.direction != 'E') ? 0 : 1);
            this.setElementVisibility(this.RightW, (displayContent.rightFrame.direction != 'W') ? 0 : 1);
        }

        if (displayContent.leftFrame.direction == 'A') {
            this.setElementVisibility(this.RightE, 1);
            this.setElementVisibility(this.RightW, 1);
        }
    }

    updateBrightness(brightnessValue) {
        // if(this.debugMode){ console.log({ function: `updateBrightness`, brightnessValue }); }

        this.MainFrame.style.filter = `brightness(${brightnessValue}%)`;
        this.toFrom.style.filter = `brightness(${brightnessValue}%)`;
        // this.inputLeftFrame.style.filter = `brightness(${brightnessKnob}%)`;
        // this.inputRightFrame.style.filter = `brightness(${brightnessKnob}%)`;
        // this.LeftN.style.filter = `brightness(${brightnessKnob}%)`;
        // this.LeftS.style.filter = `brightness(${brightnessKnob}%)`;
        // this.LeftN.style.filter = `brightness(${brightnessKnob}%)`;
        // this.LeftS.style.filter = `brightness(${brightnessKnob}%)`;

        //Set the potentiometer for the INS
        SimVar.SetSimVarValue("K:LIGHT_POTENTIOMETER_10_SET", "percent", brightnessValue);
    };


    /* HELPER UTILS */


    debug_output_buttons_annunc(format='json'){
        let output = [];
        output.push({ msg: `Annunciators` });
        output.push({ 
            msg: `MSU`,
            msu_batt: this.annunciators.msu_batt,
            msu_readyNav: this.annunciators.msu_readyNav
        });
        output.push({ 
            msg: `CDU Side`,
            cdu_insert: this.annunciators.cdu_insert,
            cdu_tk_chg: this.annunciators.cdu_tk_chg
        });
        output.push({ 
            msg: `CDU Top`,
            cdu_alert: this.annunciators.cdu_alert,
            cdu_batt: this.annunciators.cdu_batt,
            cdu_warn: this.annunciators.cdu_warn
        });
        output.push({ 
            msg: `CDU KeyPad`,
            cdu_1: this.annunciators.cdu_1,
            cdu_2: this.annunciators.cdu_2,
            cdu_3: this.annunciators.cdu_3
        });
        output.push({ 
            msg: `CDU KeyPad`,
            cdu_4: this.annunciators.cdu_4,
            cdu_5: this.annunciators.cdu_5,
            cdu_6: this.annunciators.cdu_6
        });
        output.push({ 
            msg: `CDU KeyPad`,
            cdu_7: this.annunciators.cdu_7,
            cdu_8: this.annunciators.cdu_8,
            cdu_9: this.annunciators.cdu_9
        });
        output.push({ 
            msg: `CDU KeyPad`,
            cdu_hold: this.annunciators.cdu_hold,
            cdu_0: this.annunciators.cdu_0,
            cdu_clear: this.annunciators.cdu_clear
        });
        
        output.push({ msg: `-----------------------------------------------------` });
        output.push({ msg: `Buttons` });
        output.push({ 
            msg: `CDU Side`,
            tk_chg: this.button.tk_chg,
            insertState: this.button.insertState, 
            desc:"0 = Off, 1 = Left Frame, 2 = Right Frame",
        });
        output.push({ 
            msg: `CDU Top`,
            alert: this.button.alert,
            batt: this.button.batt,
            warn: this.button.warn,
        });
        output.push({ 
            msg: `CDU KeyPad`,
            clear: this.button.clear,
            hold: this.button.hold
        });
        output.push({ 
            msg: `Remote`,
            remote: this.button.remote,
            remote_lock: this.button.remote_lock
        });
        output.push({ msg: `-----------------------------------------------------` });
        
        output.forEach((row, index) => {
            switch(format.toLowerCase()){
                case 'string' : console.log( JSON.stringify(row) ); break;
                default: console.log(row); break;
            }
        });
        
    }

    /**
    * Debug Function to output the current flight plan to the Coherent Console.
    **/
    debug_output_flightplan(format='json'){
        //Output the Flightplan to Log
        let output = [];
        output.push({ msg: `Final Flight Plan Loaded as:` });
        for (let fpIndex = 0; fpIndex < this.flightPlan.length; fpIndex++) {
            output.push({
                msg: `Waypoint: ${fpIndex}`,
                ident: this.flightPlan[fpIndex].ident,
                lat: this.flightPlan[fpIndex].lat,
                long: this.flightPlan[fpIndex].long
            });
        }
        
        output.push({
            msg: `FlightPlan Extras`,
            wptFrom: this.wptFrom,
            wptTo: this.wptTo,
            navWPTIndex: this.navWPTIndex,
            displayWPT: this.displayWPT
        });

        output.push({
            msg: `Current Position`,
            currentPosition: this.currentPosition
        });

        output.forEach((row, index) => {
            switch(format.toLowerCase()){
                case 'string' : console.log( JSON.stringify(row) ); break;
                default: console.log(row); break;
            }   
        });
    }

    setElementVisibility(_element, _show) {
        if (_element != null) {
            diffAndSetStyle(_element, StyleProperty.display, _show ? "block" : "none");
        }
    }

    convertDMSToDEG(deg = 0, min = 0, sec = 0, direction = 'E') {
        let result = deg + min / 60 + sec / 3600;
        if ((direction == 'W') || (direction == 'S')) {
            // if(this.debugMode){ console.log({function:`convertDMSToDEG`, direction}); }
            result = 0 - result;
        };
        return result
    }

    convertDEGToDMS(degrees, field = 'lat') {
        const absolute = Math.abs(degrees);
        const deg = Math.floor(absolute); // Degrees
        const minutesFloat = (absolute - deg) * 60;
        const min = Math.floor(minutesFloat); // Minutes
        const sec = ((minutesFloat - min) * 60).toFixed(2); // Seconds, rounded to 2 decimal places

        //Assume latitude
        // Direction based on sign
        let direction = degrees >= 0 ? 'N' : 'S'
        if (field == "long") {
            direction = degrees >= 0 ? 'E' : 'W'
        }

        return { deg, min, sec, direction }
    }

    formatDMS(dms, field = 'lat') {
        let formatDeg = (field == 'lat') ? dms.deg.toString().padStart(2, '0') : dms.deg.toString().padStart(3, '0');
        let min = Math.floor((dms.min + (dms.sec / 60)) * 10) / 10;
        let formatMin = (hasDec(min)) ? `${min.toString()}` : `${min.toString()}.0`;
        formatMin = formatMin.padStart(4, '0');

        return `${formatDeg}${formatMin}`;
    }

    //Convert an inputFrame array to a Float
    contentToDeg(contentArr = [], direction) {
        return (contentArr.length == 5) ?
            this.convertDMSToDEG(
                parseInt(`${contentArr[0]}${contentArr[1]}`), parseInt(`${contentArr[2]}${contentArr[3]}`),
                6 * parseInt(`${contentArr[4]}`), direction) :
            this.convertDMSToDEG(
                parseInt(`${contentArr[0]}${contentArr[1]}${contentArr[2]}`), parseInt(`${contentArr[3]}${contentArr[4]}`),
                6 * parseInt(`${contentArr[5]}`), direction);
    }
}


/**
 * Calculates initial bearing from point A to point B.
 * @param {number} lat1 Latitude of point A in decimal degrees
 * @param {number} lon1 Longitude of point A in decimal degrees
 * @param {number} lat2 Latitude of point B in decimal degrees
 * @param {number} lon2 Longitude of point B in decimal degrees
 * @returns {number} Bearing in radians
 */
function initialBearing(lat1, lon1, lat2, lon2) {
    const toRadians = (degrees) => (degrees * Math.PI) / 180;

    //if(this.debugMode){ console.log({msg:`initialBearing`, lat1, lon1, lat2, lon2 }) };

    const φ1 = toRadians(lat1);
    const φ2 = toRadians(lat2);
    
    const λ1 = toRadians(lon1);
    const λ2 = toRadians(lon2);

    const y = Math.sin(λ2-λ1) * Math.cos(φ2);
    const x = Math.cos(φ1)*Math.sin(φ2) - Math.sin(φ1)*Math.cos(φ2)*Math.cos(λ2-λ1);
    const θ = Math.atan2(y, x);

    // if(this.debugMode){console.log({msg:`initialBearing`, θ:(θ*180/Math.PI + 360) % 360 }) };
    // if(this.debugMode){console.log({msg:`initialBearing`, φ1, φ2, Δλ, pi:Math.PI }) };

    return θ;
}

/**
 * Calculates the Cross Track Distance (XTK) in nautical miles.
 * 
 * @param {number} wp1Lat - Latitude of previous waypoint in decimal degrees.
 * @param {number} wp1Lon - Longitude of previous waypoint in decimal degrees.
 * @param {number} wp2Lat - Latitude of next waypoint in decimal degrees.
 * @param {number} wp2Lon - Longitude of next waypoint in decimal degrees.
 * @param {number} aircraftLat - Latitude of current aircraft position.
 * @param {number} aircraftLon - Longitude of current aircraft position.
 * @returns {number} Cross track distance (XTK) in nautical miles.
 */
function calculateXTK(wp1Lat, wp1Lon, wp2Lat, wp2Lon, aircraftLat, aircraftLon) {
    // if(this.debugMode){ console.log({msg:`calculateXTK` }) };
    const R = 3440.065; // Earth radius in nautical miles

    // Step 1: Compute angular distance between WP1 and aircraft
    const planDistance = greatCircleDistance(wp1Lat, wp1Lon, aircraftLat, aircraftLon) / R; // convert to radians

    // Step 2: Compute bearings
    const θ13 = initialBearing(wp1Lat, wp1Lon, aircraftLat, aircraftLon);
    const θ12 = initialBearing(wp1Lat, wp1Lon, wp2Lat, wp2Lon);

    // Step 3: Calculate cross-track angular distance
    const xtkAngle = Math.asin(Math.sin(planDistance) * Math.sin(θ13 - θ12));

    // Step 4: Convert to distance
    const xtkDistance = xtkAngle * R;

    // if(this.debugMode){ console.log({msg:`calculateXTK`, xtkAngle, xtkDistance }) };
    return xtkDistance; // signed: left = negative, right = positive
}


/**
 * Calculates the Great Circle Distance between two Lat,Long pairs using the Haversine formula.
 * 
 * @param {number} lat1 - Latitude of the first point in decimal degrees.
 * @param {number} lon1 - Longitude of the first point in decimal degrees.
 * @param {number} lat2 - Latitude of the second point in decimal degrees.
 * @param {number} lon2 - Longitude of the second point in decimal degrees.
 * @returns {number} - The distance between the two points in the same unit as the radius in nautical miles.
 */
function greatCircleDistance(lat1, lon1, lat2, lon2) {
    const R = 3440.065; // Earth radius in nautical miles

    // Convert degrees to radians
    const toRadians = (degrees) => (degrees * Math.PI) / 180;

    //Limit to 2 points of accuracy for Lat/Long
    const φ1 = toRadians(Math.floor(lat1 * 100) / 100);
    const φ2 = toRadians(Math.floor(lat2 * 100) / 100);
    const Δφ = toRadians(lat2 - lat1);
    const Δλ = toRadians(lon2 - lon1);

    // Haversine formula
    const a = Math.sin(Δφ / 2) ** 2 +
        Math.cos(φ1) * Math.cos(φ2) * Math.sin(Δλ / 2) ** 2;
    const c = 2 * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a));

    return R * c; // Distance in the specified unit 
}

function calculateAutopilotHeading({
  wp1Lat, wp1Lon,
  wp2Lat, wp2Lon,
  tas,                // knots
  windSpeed,          // knots
  windDirFrom,        // degrees (true)
}) {

    const toRadians = (deg) => deg * (Math.PI / 180);
    const toDegrees = (rad) => rad * (180 / Math.PI);
  
    // Step 1: Desired Track (bearing WP1 to WP2)
    const DTK = initialBearing(wp1Lat, wp1Lon, wp2Lat, wp2Lon); // radians

    // Step 2: Wind Correction Angle
    const windDirRad = toRadians(windDirFrom);
    const wca = Math.asin((windSpeed * Math.sin(windDirRad - DTK)) / tas); // radians

    // Step 3: Corrected Heading
    let correctedHeading = DTK + wca; // radians

    // if(this.debugMode){
    //     console.log({msg:`calculateAutopilotHeading`, DTK:toDegrees(DTK).toFixed(2), wca:toDegrees(wca).toFixed(2),
    //     correctedHeadingMag: (((toDegrees(correctedHeading) + 360) % 360) - 12.17).toFixed(2) })
    // }
    
    return ( toDegrees(correctedHeading) + 360) % 360; // return heading in degrees [0–360]
}

/**
 * @description Rate of Turn = (1092.95*Tan(bank angle))/ Velocity , velocity in Knots, answer in degrees/second
 * @returns {float} degrees/second
 * 
*/
function rateOfTurn(speedKnots, bankAngle){
    return (1091 * Math.tan(bankAngle))/speedKnots
}

function hasDec(number) {
    return (number % 1 != 0)
}

function clamp(num, lower, upper) {
    return Math.min(Math.max(num, lower), upper);
}

function awaitDelay(delay) {
    return new Promise(resolve => setTimeout(() => resolve(), delay));
}

function roundToFourDecimals(num) {
      return Math.round(num * 10000) / 10000;
    // return num
}

function getHeadingDelta(current, target) {
  let delta = (target - current + 360) % 360; // normalized to 0–359

  if (delta > 180) {
    // turn left (counter-clockwise)
    return { direction: 'left', angle: 360 - delta };
  } else {
    // turn right (clockwise)
    return { direction: 'right', angle: delta };
  }
}




/**
 * PID Controller Class
 */
class PIDController {
    constructor(kp, ki, kd) {
        let i_max;
        // PID constants
        this.k_p = (typeof kp === 'number') ? kp : 1;
        this.k_i = ki || 0;
        this.k_d = kd || 0;

        // Interval of time between two updates
        // If not set, it will be automatically calculated
        this.dt = 0;

        // Maximum absolute value of sumError
        this.i_max = i_max || 0;

        this.sumError = 0;
        this.lastError = 0;
        this.lastTime = 0;

        this.target = 0; // default value, can be modified with .setTarget

    }

    update(currentValue, dt) {
        this.currentValue = currentValue;

        let error = (this.target - this.currentValue);
        // if(this.debugMode){ console.log(`error`,error); }

        this.sumError = this.sumError + error * dt;
        if (this.i_max > 0 && Math.abs(this.sumError) > this.i_max) {
            let sumSign = (this.sumError > 0) ? 1 : -1;
            this.sumError = sumSign * this.i_max;
        }
        // if(this.debugMode){ console.log(`sumError`,this.sumError); }

        let dError = (error - this.lastError) / dt;
        this.lastError = error;
        // if(this.debugMode){ console.log(`dError`,dError); }
        // if(this.debugMode){ console.log(`lastError`,this.lastError); }s

        return (this.k_p * error) + (this.k_i * this.sumError) + (this.k_d * dError);
    }

    setTarget(target) {
        this.target = target;
    }
}

registerInstrument("br_civa_ins-element", BR_CIVA_INS);
//# sourceMappingURL=BR_CIVA_INS.js.map