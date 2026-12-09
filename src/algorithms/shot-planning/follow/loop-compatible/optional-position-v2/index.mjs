import {createPlanner as createFrozenAP1} from '../optional-position-v1/index.mjs';
import {SpatialEstimate} from './estimate.mjs';import {CONFIGURATIONS} from './parameters.mjs';
export const PLANNER_ID='optional-position-v2',PLANNER_VERSION='2.0.0';
export function createPlanner({candidate,auxiliaryEnabled=false,subjectBinding}={}){if(!Object.hasOwn(CONFIGURATIONS,candidate))throw new TypeError('Explicit AP2 candidate C0 or C1 required');const parameters=CONFIGURATIONS[candidate],planner=createFrozenAP1({auxiliaryEnabled,subjectBinding});
 // Owned AP1 instance, one pinned injection point. Shared source/prototypes untouched.
 // Original measurement estimator, reference generation, state/safety/feedback all retained.
 if(auxiliaryEnabled)planner.aux=new SpatialEstimate(planner.binding,parameters);
 return Object.freeze({reset:()=>planner.reset(),step(input){const out=planner.step(input);out.diagnostics.ap2={version:PLANNER_VERSION,candidate,changedStage:'auxiliary-state-estimation-only',originalMeasurementAndReferenceUnchanged:true};return out;},inspect:()=>({...planner.inspect(),version:PLANNER_VERSION,ap2:{candidate,parameters:structuredClone(parameters),changedStage:'auxiliary-state-estimation-only'}})});
}
