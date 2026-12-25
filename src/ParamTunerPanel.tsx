import {
  Immutable,
  MessageEvent,
  PanelExtensionContext,
  SettingsTreeAction,
  SettingsTreeNodes,
  Topic,
} from "@foxglove/extension";
import {
  CSSProperties,
  ReactElement,
  useCallback,
  useEffect,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
} from "react";
import { createRoot } from "react-dom/client";

type VehicleProfile = "rov" | "usv";

type GroupId = "rov-attitude" | "rov-pos" | "usv-ctrl";

type PanelConfig = {
  prefix: string;
  commandTopic: string;
  ackTopic: string;
  profile: VehicleProfile;
};

type ParamDef = {
  name: string;
  min: number;
  max: number;
  step: number;
  defaultValue: number;
};

type ParamGroup = {
  id: GroupId;
  label: string;
  profile: VehicleProfile;
  params: readonly ParamDef[];
};

type StringMsg = {
  data?: unknown;
};

type AckStatus = {
  ok: boolean;
  detail: string;
};

const DEFAULT_CONFIG: PanelConfig = {
  prefix: "",
  commandTopic: "",
  ackTopic: "",
  profile: "rov",
};

const STRING_SCHEMA = "std_msgs/msg/String";

const STRING_ADVERTISE_OPTIONS = {
  datatypes: new Map([
    [
      STRING_SCHEMA,
      {
        definitions: [{ name: "data", type: "string" }],
      },
    ],
  ]),
};

const PARAM_GROUPS: readonly ParamGroup[] = [
  {
    id: "rov-attitude",
    label: "ROV Attitude (ATC_*)",
    profile: "rov",
    params: [
      { name: "ATC_ANG_RLL_P", min: 0, max: 12, step: 0.1, defaultValue: 4.5 },
      { name: "ATC_ANG_PIT_P", min: 0, max: 12, step: 0.1, defaultValue: 4.5 },
      { name: "ATC_ANG_YAW_P", min: 0, max: 12, step: 0.1, defaultValue: 4.5 },
      { name: "ATC_RAT_RLL_P", min: 0, max: 1, step: 0.005, defaultValue: 0.135 },
      { name: "ATC_RAT_RLL_I", min: 0, max: 1, step: 0.005, defaultValue: 0.135 },
      { name: "ATC_RAT_RLL_D", min: 0, max: 0.05, step: 0.0005, defaultValue: 0.0036 },
      { name: "ATC_RAT_PIT_P", min: 0, max: 1, step: 0.005, defaultValue: 0.135 },
      { name: "ATC_RAT_PIT_I", min: 0, max: 1, step: 0.005, defaultValue: 0.135 },
      { name: "ATC_RAT_PIT_D", min: 0, max: 0.05, step: 0.0005, defaultValue: 0.0036 },
      { name: "ATC_RAT_YAW_P", min: 0, max: 1, step: 0.005, defaultValue: 0.18 },
      { name: "ATC_RAT_YAW_I", min: 0, max: 0.5, step: 0.002, defaultValue: 0.018 },
      { name: "ATC_RAT_YAW_D", min: 0, max: 0.05, step: 0.0005, defaultValue: 0 },
    ],
  },
  {
    id: "rov-pos",
    label: "ROV Depth/Pos (PSC_*)",
    profile: "rov",
    params: [
      { name: "PSC_D_POS_P", min: 0, max: 5, step: 0.05, defaultValue: 1 },
      { name: "PSC_D_VEL_P", min: 0, max: 15, step: 0.1, defaultValue: 5 },
      { name: "PSC_D_ACC_P", min: 0, max: 3, step: 0.05, defaultValue: 0.5 },
      { name: "PSC_D_ACC_I", min: 0, max: 3, step: 0.05, defaultValue: 1 },
      { name: "PSC_D_ACC_D", min: 0, max: 0.2, step: 0.005, defaultValue: 0 },
      { name: "PSC_NE_POS_P", min: 0, max: 5, step: 0.05, defaultValue: 1 },
      { name: "PSC_NE_VEL_P", min: 0, max: 10, step: 0.1, defaultValue: 2 },
      { name: "PSC_NE_VEL_I", min: 0, max: 5, step: 0.05, defaultValue: 1 },
    ],
  },
  {
    id: "usv-ctrl",
    label: "USV Steering/Speed",
    profile: "usv",
    params: [
      { name: "ATC_STR_RAT_P", min: 0, max: 2, step: 0.01, defaultValue: 0.2 },
      { name: "ATC_STR_RAT_I", min: 0, max: 2, step: 0.01, defaultValue: 0.2 },
      { name: "ATC_STR_RAT_D", min: 0, max: 0.2, step: 0.005, defaultValue: 0 },
      { name: "ATC_SPEED_P", min: 0, max: 2, step: 0.01, defaultValue: 0.2 },
      { name: "ATC_SPEED_I", min: 0, max: 2, step: 0.01, defaultValue: 0.2 },
      { name: "ACRO_TURN_RATE", min: 10, max: 360, step: 5, defaultValue: 180 },
      { name: "CRUISE_SPEED", min: 0.1, max: 10, step: 0.1, defaultValue: 2 },
      { name: "CRUISE_THROTTLE", min: 0, max: 100, step: 1, defaultValue: 50 },
    ],
  },
];

function buildInitialParamValues(): Record<string, string> {
  const values: Record<string, string> = {};
  for (const group of PARAM_GROUPS) {
    for (const param of group.params) {
      values[param.name] = String(param.defaultValue);
    }
  }
  return values;
}

function normalizePrefix(raw: string): string {
  const trimmed = raw.trim().replace(/[^A-Za-z0-9_/]/g, "_");
  if (trimmed.length === 0 || trimmed === "/") {
    return "";
  }
  const withLeading = trimmed.startsWith("/") ? trimmed : `/${trimmed}`;
  return withLeading.replace(/\/+$/, "");
}

function detectPrefixesFromTopics(topics: readonly Topic[]): string[] {
  for (const suffix of ["/mav/ack", "/odometry"]) {
    const prefixes = topics
      .filter((topic) => topic.name.endsWith(suffix))
      .map((topic) => topic.name.slice(0, -suffix.length));
    if (prefixes.length > 0) {
      return Array.from(new Set(prefixes));
    }
  }
  return [];
}

function parseInitialConfig(initialState: unknown): PanelConfig {
  if (typeof initialState !== "object" || initialState == undefined) {
    return { ...DEFAULT_CONFIG };
  }
  const raw = initialState as Partial<Record<keyof PanelConfig, unknown>>;
  const profile: VehicleProfile = raw.profile === "usv" ? "usv" : "rov";
  return {
    prefix: typeof raw.prefix === "string" ? raw.prefix.trim() : DEFAULT_CONFIG.prefix,
    commandTopic:
      typeof raw.commandTopic === "string" ? raw.commandTopic.trim() : DEFAULT_CONFIG.commandTopic,
    ackTopic: typeof raw.ackTopic === "string" ? raw.ackTopic.trim() : DEFAULT_CONFIG.ackTopic,
    profile,
  };
}

function buildSettingsTree(
  config: PanelConfig,
  effectivePrefix: string | undefined,
  resolvedCommandTopic: string,
  resolvedAckTopic: string,
): SettingsTreeNodes {
  return {
    general: {
      label: "General",
      fields: {
        profile: {
          label: "Vehicle Profile",
          input: "select",
          value: config.profile,
          options: [
            { label: "ROV (ArduSub)", value: "rov" },
            { label: "USV (ArduRover)", value: "usv" },
          ],
        },
        prefix: {
          label: "Topic Prefix",
          input: "string",
          value: config.prefix,
          placeholder: effectivePrefix ? `${effectivePrefix} (auto)` : "auto-detect",
        },
        commandTopic: {
          label: "Command Topic",
          input: "string",
          value: config.commandTopic,
          placeholder: resolvedCommandTopic,
        },
        ackTopic: {
          label: "ACK Topic",
          input: "string",
          value: config.ackTopic,
          placeholder: resolvedAckTopic,
        },
      },
    },
  };
}

function parseAckMessage(raw: string): AckStatus {
  const trimmed = raw.trim();
  if (trimmed.length === 0) {
    return { ok: true, detail: "Empty ACK" };
  }
  try {
    const parsed: unknown = JSON.parse(trimmed);
    if (typeof parsed === "object" && parsed != undefined) {
      const obj = parsed as Record<string, unknown>;
      let ok = true;
      if (typeof obj.ok === "boolean") {
        ok = obj.ok;
      } else if (typeof obj.success === "boolean") {
        ok = obj.success;
      } else if (typeof obj.status === "string") {
        const lower = obj.status.toLowerCase();
        ok = lower === "ok" || lower === "accepted" || lower === "success";
      } else if (typeof obj.error === "string" && obj.error.length > 0) {
        ok = false;
      }

      const parts: string[] = [];
      if (typeof obj.name === "string" && obj.name.length > 0) {
        if (typeof obj.value === "number" || typeof obj.value === "string") {
          parts.push(`${obj.name}=${String(obj.value)}`);
        } else {
          parts.push(obj.name);
        }
      }
      const msgText =
        typeof obj.detail === "string"
          ? obj.detail
          : typeof obj.message === "string"
            ? obj.message
            : typeof obj.error === "string"
              ? obj.error
              : typeof obj.cmd === "string"
                ? obj.cmd
                : "";
      if (msgText.length > 0) {
        parts.push(msgText);
      }

      return {
        ok,
        detail: parts.length > 0 ? parts.join(" · ") : trimmed,
      };
    }
  } catch {
    // Non-JSON plain text ACK
  }

  const upper = trimmed.toUpperCase();
  const isErr = upper.startsWith("ERR") || upper.startsWith("FAIL") || upper.startsWith("NACK");
  return {
    ok: !isErr,
    detail: trimmed,
  };
}

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

function FlatButton({
  label,
  disabled,
  active,
  onClick,
  style,
}: {
  label: string;
  disabled?: boolean;
  active?: boolean;
  onClick: () => void;
  style?: CSSProperties;
}): ReactElement {
  const [hovered, setHovered] = useState(false);

  const backgroundColor =
    disabled === true
      ? "#1b1b22"
      : active === true
        ? "#2e2e39"
        : hovered
          ? "#2e2e39"
          : "#24242d";

  return (
    <button
      type="button"
      disabled={disabled}
      onClick={onClick}
      onMouseEnter={() => {
        setHovered(true);
      }}
      onMouseLeave={() => {
        setHovered(false);
      }}
      style={{
        ...styles.button,
        backgroundColor,
        color: disabled === true ? "#5a5a66" : "#e4e4e7",
        borderColor: active === true ? "#4a4a58" : "#2d2d36",
        cursor: disabled === true ? "not-allowed" : "pointer",
        ...style,
      }}
    >
      {label}
    </button>
  );
}

function ParamRow({
  param,
  valueText,
  canPublish,
  onChange,
  onSend,
}: {
  param: ParamDef;
  valueText: string;
  canPublish: boolean;
  onChange: (name: string, next: string) => void;
  onSend: (name: string, value: number) => void;
}): ReactElement {
  const parsed = Number(valueText);
  const isValid = valueText.trim().length > 0 && Number.isFinite(parsed);
  const sliderVal = isValid ? clamp(parsed, param.min, param.max) : param.defaultValue;

  const handleSend = useCallback(() => {
    if (isValid && canPublish) {
      onSend(param.name, parsed);
    }
  }, [canPublish, isValid, onSend, param.name, parsed]);

  return (
    <div style={styles.paramRow}>
      <span style={styles.paramName} title={param.name}>
        {param.name}
      </span>
      <input
        type="range"
        className="pt-range"
        min={param.min}
        max={param.max}
        step={param.step}
        value={sliderVal}
        onChange={(e) => {
          onChange(param.name, e.target.value);
        }}
        style={styles.slider}
        aria-label={param.name}
      />
      <input
        type="number"
        step={param.step}
        value={valueText}
        onChange={(e) => {
          onChange(param.name, e.target.value);
        }}
        onKeyDown={(e) => {
          if (e.key === "Enter") {
            handleSend();
          }
        }}
        style={styles.numberInput}
        aria-label={`${param.name} value`}
      />
      <FlatButton
        label="Send"
        disabled={!canPublish || !isValid}
        onClick={handleSend}
        style={styles.sendBtn}
      />
    </div>
  );
}

function ParamTunerPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [config, setConfig] = useState<PanelConfig>(() => parseInitialConfig(context.initialState));
  const [topics, setTopics] = useState<readonly Topic[]>([]);
  const [activeGroup, setActiveGroup] = useState<GroupId>(() =>
    config.profile === "usv" ? "usv-ctrl" : "rov-attitude",
  );
  const [paramValues, setParamValues] = useState<Record<string, string>>(buildInitialParamValues);
  const [customName, setCustomName] = useState<string>("");
  const [customValue, setCustomValue] = useState<string>("0");
  const [whilePaused, setWhilePaused] = useState<boolean>(false);
  const [canPublish, setCanPublish] = useState<boolean>(false);
  const [ack, setAck] = useState<AckStatus | undefined>(undefined);
  const [lastSent, setLastSent] = useState<string | undefined>(undefined);
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();

  const advertisedTopicRef = useRef<string | undefined>(undefined);
  const editedForTopicRef = useRef<string>("");

  const detectedPrefixes = useMemo(() => detectPrefixesFromTopics(topics), [topics]);
  const effectivePrefix = useMemo(() => {
    if (config.prefix.length > 0) {
      return normalizePrefix(config.prefix);
    }
    return detectedPrefixes.length === 1 ? detectedPrefixes[0] : undefined;
  }, [config.prefix, detectedPrefixes]);

  const resolvedCommandTopic = useMemo(() => {
    if (config.commandTopic.length > 0) {
      return config.commandTopic;
    }
    return effectivePrefix != undefined ? `${effectivePrefix}/mav/command` : "";
  }, [config.commandTopic, effectivePrefix]);

  const resolvedAckTopic = useMemo(() => {
    if (config.ackTopic.length > 0) {
      return config.ackTopic;
    }
    return effectivePrefix != undefined ? `${effectivePrefix}/mav/ack` : "";
  }, [config.ackTopic, effectivePrefix]);

  const needsPrefix =
    detectedPrefixes.length > 1 &&
    (resolvedCommandTopic.length === 0 || resolvedAckTopic.length === 0);

  useEffect(() => {
    context.saveState(config);
  }, [config, context]);

  useEffect(() => {
    const actionHandler = (action: SettingsTreeAction): void => {
      if (action.action !== "update") {
        return;
      }
      const { path, value } = action.payload;
      if (path[0] !== "general" || path.length < 2) {
        return;
      }
      const field = path[1];
      setConfig((prev) => {
        if (field === "profile" && (value === "rov" || value === "usv")) {
          setActiveGroup(value === "usv" ? "usv-ctrl" : "rov-attitude");
          return { ...prev, profile: value };
        }
        if (field === "prefix" && typeof value === "string") {
          return { ...prev, prefix: value.trim() };
        }
        if (field === "commandTopic" && typeof value === "string") {
          return { ...prev, commandTopic: value.trim() };
        }
        if (field === "ackTopic" && typeof value === "string") {
          return { ...prev, ackTopic: value.trim() };
        }
        return prev;
      });
    };

    context.updatePanelSettingsEditor({
      actionHandler,
      nodes: buildSettingsTree(config, effectivePrefix, resolvedCommandTopic, resolvedAckTopic),
    });
  }, [config, context, effectivePrefix, resolvedAckTopic, resolvedCommandTopic]);

  useLayoutEffect(() => {
    context.watch("topics");
    context.watch("currentFrame");

    context.onRender = (renderState, done) => {
      setRenderDone(() => done);

      if (renderState.topics != undefined) {
        setTopics(renderState.topics);
      }

      if (renderState.currentFrame != undefined && renderState.currentFrame.length > 0) {
        const events = renderState.currentFrame as Immutable<MessageEvent[]>;
        for (let i = events.length - 1; i >= 0; i--) {
          const event = events[i];
          if (event?.topic !== resolvedAckTopic) {
            continue;
          }
          const msg = event.message as StringMsg | undefined;
          if (msg != undefined && typeof msg.data === "string") {
            setAck(parseAckMessage(msg.data));
            break;
          }
        }
      }
    };
  }, [context, resolvedAckTopic]);

  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  useEffect(() => {
    setAck(undefined);
    setLastSent(undefined);
    // Unsent values outlive a dropped connection, but never reach another vehicle.
    if (resolvedCommandTopic.length > 0 && resolvedCommandTopic !== editedForTopicRef.current) {
      editedForTopicRef.current = resolvedCommandTopic;
      setParamValues(buildInitialParamValues());
      setCustomName("");
      setCustomValue("0");
    }
  }, [resolvedAckTopic, resolvedCommandTopic]);

  useEffect(() => {
    context.subscribe(resolvedAckTopic.length > 0 ? [{ topic: resolvedAckTopic }] : []);
    return () => {
      context.subscribe([]);
    };
  }, [context, resolvedAckTopic]);

  useEffect(() => {
    const prevTopic = advertisedTopicRef.current;
    if (prevTopic != undefined && prevTopic !== resolvedCommandTopic) {
      try {
        context.unadvertise?.(prevTopic);
      } catch {
        // Ignore unadvertise errors on disconnect
      }
      advertisedTopicRef.current = undefined;
    }

    if (
      resolvedCommandTopic.length === 0 ||
      context.advertise == undefined ||
      context.publish == undefined
    ) {
      setCanPublish(false);
      return;
    }

    try {
      context.advertise(resolvedCommandTopic, STRING_SCHEMA, STRING_ADVERTISE_OPTIONS);
      advertisedTopicRef.current = resolvedCommandTopic;
      setCanPublish(true);
    } catch {
      advertisedTopicRef.current = undefined;
      setCanPublish(false);
    }

    return () => {
      const current = advertisedTopicRef.current;
      if (current != undefined) {
        try {
          context.unadvertise?.(current);
        } catch {
          // Ignore unadvertise errors on unmount
        }
        advertisedTopicRef.current = undefined;
      }
    };
  }, [context, resolvedCommandTopic]);

  const sendParam = useCallback(
    (rawName: string, value: number) => {
      const name = rawName.trim().toUpperCase();
      if (name.length === 0 || !Number.isFinite(value) || !canPublish || context.publish == undefined) {
        return;
      }
      const payload = JSON.stringify({
        cmd: "set_param",
        name,
        value,
        ...(whilePaused ? { while_paused: true } : {}),
      });
      try {
        context.publish(resolvedCommandTopic, { data: payload });
        setLastSent(`${name}=${value}`);
      } catch (err) {
        const message = err instanceof Error ? err.message : "Publish failed";
        setAck({ ok: false, detail: message });
      }
    },
    [canPublish, context, resolvedCommandTopic, whilePaused],
  );

  const handleParamChange = useCallback((name: string, next: string) => {
    setParamValues((prev) => ({ ...prev, [name]: next }));
  }, []);

  const currentGroup = useMemo(
    () => PARAM_GROUPS.find((g) => g.id === activeGroup) ?? PARAM_GROUPS[0]!,
    [activeGroup],
  );

  const customParsed = Number(customValue);
  const customValid =
    customName.trim().length > 0 &&
    customValue.trim().length > 0 &&
    Number.isFinite(customParsed);

  const handleApplyCustom = useCallback(() => {
    if (customValid && canPublish) {
      sendParam(customName, customParsed);
    }
  }, [canPublish, customName, customParsed, customValid, sendParam]);

  return (
    <div style={styles.root}>
      <style>{RANGE_CSS}</style>

      <div style={styles.header}>
        <span style={styles.headerTitle}>Param &amp; PID Tuner</span>
        <span style={styles.headerTopic} title={resolvedCommandTopic}>
          {resolvedCommandTopic || "no vehicle"}
        </span>
        <span
          style={{
            ...styles.statusBadge,
            color: canPublish ? "#4ade80" : "#8e8e98",
            borderColor: canPublish ? "#274435" : "#2d2d36",
          }}
        >
          {canPublish ? "Live" : "Read-Only"}
        </span>
      </div>

      {needsPrefix && (
        <div style={styles.notice}>
          Several vehicles: {detectedPrefixes.join(", ")}. Set Topic Prefix in the panel settings.
        </div>
      )}

      <div style={styles.tabBar}>
        {PARAM_GROUPS.map((group) => (
          <FlatButton
            key={group.id}
            label={group.label}
            active={group.id === currentGroup.id}
            onClick={() => {
              setActiveGroup(group.id);
            }}
            style={styles.tabBtn}
          />
        ))}
      </div>

      <div style={styles.listContainer}>
        {currentGroup.params.map((param) => (
          <ParamRow
            key={param.name}
            param={param}
            valueText={paramValues[param.name] ?? String(param.defaultValue)}
            canPublish={canPublish}
            onChange={handleParamChange}
            onSend={sendParam}
          />
        ))}
      </div>

      <div style={styles.customSection}>
        <span style={styles.sectionLabel}>Custom</span>
        <input
          type="text"
          placeholder="PARAM_NAME"
          value={customName}
          onChange={(e) => {
            setCustomName(e.target.value);
          }}
          onKeyDown={(e) => {
            if (e.key === "Enter") {
              handleApplyCustom();
            }
          }}
          style={styles.customNameInput}
          aria-label="Custom parameter name"
        />
        <input
          type="number"
          step="any"
          value={customValue}
          onChange={(e) => {
            setCustomValue(e.target.value);
          }}
          onKeyDown={(e) => {
            if (e.key === "Enter") {
              handleApplyCustom();
            }
          }}
          style={styles.numberInput}
          aria-label="Custom parameter value"
        />
        <FlatButton
          label="Apply"
          disabled={!canPublish || !customValid}
          onClick={handleApplyCustom}
          style={styles.sendBtn}
        />
      </div>

      <div style={styles.footer}>
        <span style={styles.footerLabel}>ACK</span>
        <span
          style={{
            ...styles.ackBadge,
            color: ack == undefined ? "#8e8e98" : ack.ok ? "#4ade80" : "#f87171",
          }}
        >
          {ack == undefined ? "--" : ack.ok ? "OK" : "ERR"}
        </span>
        <span
          style={styles.ackDetail}
          title={ack != undefined ? ack.detail : lastSent ?? resolvedAckTopic}
        >
          {ack != undefined
            ? ack.detail
            : lastSent != undefined
              ? `Sent ${lastSent}`
              : resolvedAckTopic.length > 0
                ? `Listening on ${resolvedAckTopic}`
                : "No vehicle selected"}
        </span>
        <label
          style={styles.checkboxLabel}
          title="Send even while the simulation is paused; the value takes effect on resume"
        >
          <input
            type="checkbox"
            checked={whilePaused}
            onChange={(e) => {
              setWhilePaused(e.target.checked);
            }}
            style={{ margin: 0, accentColor: "#8b7cf6" }}
          />
          While paused
        </label>
      </div>
    </div>
  );
}

const RANGE_CSS = `
.pt-range {
  -webkit-appearance: none;
  appearance: none;
  height: 4px;
  background: #2d2d36;
  border-radius: 2px;
  outline: none;
}
.pt-range::-webkit-slider-thumb {
  -webkit-appearance: none;
  appearance: none;
  width: 11px;
  height: 11px;
  border-radius: 2px;
  background: #8e8e98;
  border: 1px solid #121217;
  cursor: pointer;
}
.pt-range::-webkit-slider-thumb:hover {
  background: #e4e4e7;
}
.pt-range::-moz-range-thumb {
  width: 11px;
  height: 11px;
  border-radius: 2px;
  background: #8e8e98;
  border: 1px solid #121217;
  cursor: pointer;
}
.pt-range::-moz-range-thumb:hover {
  background: #e4e4e7;
}
`;

const styles: Record<string, CSSProperties> = {
  root: {
    display: "flex",
    flexDirection: "column",
    height: "100%",
    width: "100%",
    backgroundColor: "#121217",
    color: "#e4e4e7",
    fontFamily: "system-ui, -apple-system, sans-serif",
    fontSize: 11,
    boxSizing: "border-box",
    overflow: "hidden",
    userSelect: "none",
  },
  header: {
    display: "flex",
    flexDirection: "row",
    flexWrap: "nowrap",
    alignItems: "center",
    gap: 8,
    padding: "6px 8px",
    backgroundColor: "#1b1b22",
    borderBottom: "1px solid #2d2d36",
    flexShrink: 0,
  },
  headerTitle: {
    fontSize: 11,
    fontWeight: 600,
    color: "#e4e4e7",
    whiteSpace: "nowrap",
    flexShrink: 0,
  },
  headerTopic: {
    flex: 1,
    minWidth: 0,
    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
    fontVariantNumeric: "tabular-nums",
    fontSize: 10,
    color: "#8e8e98",
    whiteSpace: "nowrap",
    overflow: "hidden",
    textOverflow: "ellipsis",
  },
  statusBadge: {
    width: 64,
    textAlign: "center",
    fontSize: 10,
    fontWeight: 500,
    padding: "2px 4px",
    borderRadius: 3,
    border: "1px solid #2d2d36",
    backgroundColor: "#121217",
    whiteSpace: "nowrap",
    flexShrink: 0,
  },
  notice: {
    padding: "6px 8px",
    color: "#f59e0b",
    borderBottom: "1px solid #2d2d36",
    flexShrink: 0,
  },
  tabBar: {
    display: "flex",
    flexDirection: "row",
    flexWrap: "nowrap",
    gap: 4,
    padding: "6px 8px",
    backgroundColor: "#121217",
    borderBottom: "1px solid #2d2d36",
    flexShrink: 0,
  },
  tabBtn: {
    flex: 1,
    minWidth: 0,
    overflow: "hidden",
    textOverflow: "ellipsis",
    whiteSpace: "nowrap",
    padding: "4px 6px",
    fontSize: 10,
  },
  listContainer: {
    flex: 1,
    minHeight: 0,
    overflowY: "auto",
    padding: "6px 8px",
    display: "flex",
    flexDirection: "column",
    gap: 4,
  },
  paramRow: {
    display: "flex",
    flexDirection: "row",
    flexWrap: "nowrap",
    alignItems: "center",
    gap: 8,
    padding: "4px 6px",
    backgroundColor: "#1b1b22",
    border: "1px solid #2d2d36",
    borderRadius: 3,
  },
  paramName: {
    width: 118,
    flexShrink: 0,
    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
    fontSize: 11,
    color: "#e4e4e7",
    whiteSpace: "nowrap",
    overflow: "hidden",
    textOverflow: "ellipsis",
  },
  slider: {
    flex: 1,
    minWidth: 48,
    margin: 0,
  },
  numberInput: {
    width: 68,
    flexShrink: 0,
    padding: "3px 5px",
    backgroundColor: "#121217",
    color: "#e4e4e7",
    border: "1px solid #2d2d36",
    borderRadius: 3,
    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
    fontVariantNumeric: "tabular-nums",
    fontSize: 11,
    textAlign: "right",
    outline: "none",
    boxSizing: "border-box",
  },
  button: {
    padding: "3px 8px",
    borderRadius: 3,
    border: "1px solid #2d2d36",
    fontFamily: "system-ui, -apple-system, sans-serif",
    fontSize: 10,
    fontWeight: 500,
    lineHeight: "14px",
    flexShrink: 0,
  },
  sendBtn: {
    width: 48,
    textAlign: "center",
  },
  customSection: {
    display: "flex",
    flexDirection: "row",
    flexWrap: "nowrap",
    alignItems: "center",
    gap: 6,
    padding: "6px 8px",
    backgroundColor: "#1b1b22",
    borderTop: "1px solid #2d2d36",
    flexShrink: 0,
  },
  sectionLabel: {
    fontSize: 10,
    color: "#8e8e98",
    whiteSpace: "nowrap",
    flexShrink: 0,
  },
  customNameInput: {
    flex: 1,
    minWidth: 0,
    padding: "3px 6px",
    backgroundColor: "#121217",
    color: "#e4e4e7",
    border: "1px solid #2d2d36",
    borderRadius: 3,
    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
    fontSize: 11,
    outline: "none",
    boxSizing: "border-box",
  },
  footer: {
    display: "flex",
    flexDirection: "row",
    flexWrap: "nowrap",
    alignItems: "center",
    gap: 6,
    padding: "5px 8px",
    backgroundColor: "#121217",
    borderTop: "1px solid #2d2d36",
    flexShrink: 0,
  },
  footerLabel: {
    fontSize: 10,
    color: "#8e8e98",
    whiteSpace: "nowrap",
    flexShrink: 0,
  },
  ackBadge: {
    width: 28,
    textAlign: "center",
    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
    fontSize: 10,
    fontWeight: 600,
    whiteSpace: "nowrap",
    flexShrink: 0,
  },
  ackDetail: {
    flex: 1,
    minWidth: 0,
    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
    fontVariantNumeric: "tabular-nums",
    fontSize: 10,
    color: "#8e8e98",
    whiteSpace: "nowrap",
    overflow: "hidden",
    textOverflow: "ellipsis",
  },
  checkboxLabel: {
    display: "inline-flex",
    alignItems: "center",
    gap: 6,
    marginLeft: "auto",
    color: "#8e8e98",
    cursor: "pointer",
    flexShrink: 0,
  },
};

export function initParamTunerPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<ParamTunerPanel context={context} />);

  return () => {
    root.unmount();
  };
}
