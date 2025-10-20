class SCREEN extends BaseInstrument {
    constructor() {
        super();
        this.mode = 0;
    }
    get templateID() { return "SCREEN"; }
    connectedCallback() {
        super.connectedCallback();
        this.digitThousands = this.getChildById("Thousands");
        this.digitHundreds = this.getChildById("Hundreds");
        this.digitTens = this.getChildById("Tens");
		this.digitUnits = this.getChildById("Units");
    }
    disconnectedCallback() {
        super.disconnectedCallback();
    }
    onInteractionEvent(_args) {
        // if (this.isElectricityAvailable()) {
            // if (_args[0] == "adf_AntAdf") {
            // }
            // else if (_args[0] == "adf_bfo") {
            // }
            // else if (_args[0] == "adf_FltEt") {
            // }
            // else if (_args[0] == "adf_SetRst") {
            // }
        // }
    }
    Update() {
        super.Update();
        if (this.isElectricityAvailable()) {
            let value = this.getValue();
			let Units = Math.max(Math.floor((value % 10)),0);
            let Tens = Math.max(Math.floor((value % 100) / 10),0);
            let Hundreds = Math.max(Math.floor((value % 1000) / 100),0);
            let Thousands = Math.max(Math.floor(value / 1000),0);
            diffAndSetText(this.digitThousands, Thousands + '');
            diffAndSetText(this.digitHundreds, Hundreds + '');
            diffAndSetText(this.digitTens, Tens + '');
			diffAndSetText(this.digitUnits, Units + '');
        }
        else {
            diffAndSetText(this.digitThousands, "");
            diffAndSetText(this.digitHundreds, "");
            diffAndSetText(this.digitTens, "");
			diffAndSetText(this.digitUnits, "");
        }
    }
    getValue() {
        if(SimVar.GetSimVarValue("L:INS_AUTO_MAN", "Bool")==false){
            return SimVar.GetSimVarValue("GPS WP DISTANCE", "nautical mile");
        }
        else{
            return SimVar.GetSimVarValue("L:CIVA_WPT_DIST", "nmile");
        }
    }
}
registerInstrument("dtg-element", SCREEN);
//# sourceMappingURL=SCREEN.js.map