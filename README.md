# MAVLink Param & PID Tuner (`foxglove-mavlink-param-tuner`)

Live ArduPilot PID and parameter tuner panel for Foxglove Studio using the MAVLink JSON command bus.

## Features

- **Preset Parameter Groups**: Tabbed presets for ROV Attitude (`ATC_*`), ROV Depth/Position (`PSC_*`), and USV Steering/Speed (`ATC_STR_*`, `ATC_SPEED_*`, `ACRO_TURN_RATE`, `CRUISE_SPEED`, `CRUISE_THROTTLE`).
- **Slider & Numeric Controls**: Each parameter row provides a range slider, numeric input, and `Send` button (also triggered with `Enter`).
- **Custom Parameter Input**: Send any ArduPilot parameter name and numeric value directly from the custom row.
- **Topic Auto-Detection**: Automatically infers the vehicle topic prefix from `*/mav/ack` or `*/odometry` when left blank. With several vehicles nothing is sent until `Topic Prefix` or `Command Topic` selects one.
- **Read-Only Fallback**: Automatically detects whether the active Foxglove data source supports publishing and switches to `Read-Only` mode during MCAP playback or read-only sessions.
- **ACK Feedback**: Subscribes to the ACK topic and displays the latest `OK` / `ERR` status and detail in the footer.
- **While paused**: Parameters are refused while the simulation is paused. With this checkbox they are sent anyway and take effect, unconfirmed, on resume.

## Topics & Message Schemas

| Direction | Setting | Default Topic | Schema | Payload |
| --- | --- | --- | --- | --- |
| Publish | Command Topic (`commandTopic`) | `<prefix>/mav/command` | `std_msgs/msg/String` | `{"cmd":"set_param","name":"<PARAM>","value":<number>}` |
| Subscribe | ACK Topic (`ackTopic`) | `<prefix>/mav/ack` | `std_msgs/msg/String` | JSON (`ok`/`status`, `name`, `value`, `detail`/`message`/`error`) or plain text |

## Panel Settings

Configure the panel from the Foxglove Studio settings sidebar under **General**:

- `Vehicle Profile` (`profile`): `ROV (ArduSub)` or `USV (ArduRover)`
- `Topic Prefix` (`prefix`): Optional vehicle namespace prefix; auto-detected from `*/mav/ack` or `*/odometry` when empty and only one vehicle is present
- `Command Topic` (`commandTopic`): Overrides `<prefix>/mav/command`
- `ACK Topic` (`ackTopic`): Overrides `<prefix>/mav/ack`

## Installation

### Build and Package (`.foxe`)

```sh
npm install
npm run build
npm run package
```

Drag and drop the generated `.foxe` file into Foxglove Studio, or install it via **Settings -> Extensions -> Install local extension**.

### Local Development Install

```sh
npm run local-install
```

Reload Foxglove Studio (`Ctrl+R`) and add the **Param & PID Tuner** panel to your layout.
