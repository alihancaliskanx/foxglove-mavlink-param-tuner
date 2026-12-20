import { ExtensionContext } from "@foxglove/extension";

import { initParamTunerPanel } from "./ParamTunerPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "MAVLink Param & PID Tuner",
    initPanel: initParamTunerPanel,
  });
}
