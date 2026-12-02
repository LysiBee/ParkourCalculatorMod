package de.legoshi.parkourcalc.core.autosolver;

import de.legoshi.parkourcalc.core.ui.InputData;
import de.legoshi.parkourcalc.core.ui.InputRow;

public final class MacroExport {

    private MacroExport() {
    }

    public static void apply(Route route, InputData data) {
        data.clear();
        for (int i = 0; i < route.ticks(); i++) {
            int mask = route.masks[i];
            InputRow row = new InputRow();
            row.setKeyActive(InputRow.Key.W, InputMask.has(mask, InputMask.W));
            row.setKeyActive(InputRow.Key.A, InputMask.has(mask, InputMask.A));
            row.setKeyActive(InputRow.Key.S, InputMask.has(mask, InputMask.S));
            row.setKeyActive(InputRow.Key.D, InputMask.has(mask, InputMask.D));
            row.setKeyActive(InputRow.Key.SPRINT, InputMask.has(mask, InputMask.SPRINT));
            row.setKeyActive(InputRow.Key.SNEAK, InputMask.has(mask, InputMask.SNEAK));
            row.setKeyActive(InputRow.Key.JUMP, InputMask.has(mask, InputMask.JUMP));
            row.setYaw(route.yaws[i]);
            row.setPitch(0.0F);
            data.insertRow(data.size(), row);
        }
    }

    public static InputData toInputData(Route route) {
        InputData data = new InputData();
        apply(route, data);
        return data;
    }
}
