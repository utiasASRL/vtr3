import React from "react";
import ReactDOM from "react-dom";
import "@fontsource/roboto";

import Console from "./console/Console";

// The mission console (src/console) replaces the previous single- and multi-robot GUIs.
// Each robot runs vtr_gui's robot_bridge; this page connects to the robots in ?robots=.
ReactDOM.render(
  <React.StrictMode>
    <Console />
  </React.StrictMode>,
  document.getElementById("root")
);
