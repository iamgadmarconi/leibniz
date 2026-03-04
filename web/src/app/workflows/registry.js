import { generalWorkflowPlugin } from "./plugins/general.js";
import { cr3bpWorkflowPlugin } from "./plugins/cr3bp.js";
import { interplanetaryWorkflowPlugin } from "./plugins/interplanetary.js";

export const workflowRegistry = [
  generalWorkflowPlugin,
  cr3bpWorkflowPlugin,
  interplanetaryWorkflowPlugin,
];
