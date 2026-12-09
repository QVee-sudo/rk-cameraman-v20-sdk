import {id,pixelsBox,normalizedBox,iou} from './protocol.mjs';
// Strictly use publicly accepted boxes; rawBBox/rawScore/GT/world never substitute them.
export function selectedBox(frame,result,selection,expectedClass){
 if(result.status==='error')return {stop:'model-error'};
 if(Object.hasOwn(result,'state')){
  if(result.selectionId!==selection.selectionId)return {ignore:'old-or-unmatched-selection'};
  if(result.logicalSubjectId!==undefined&&result.logicalSubjectId!==selection.logicalSubjectId)return {stop:'logical-subject-mismatch'};
  if(result.sourceFrameIndex!==undefined&&result.sourceFrameIndex!==frame.frameIndex)return {stop:'source-frame-index-mismatch'};
  if(result.state==='lost'||result.state==='error')return {stop:`tracker-${result.state}`};
  if(result.state==='uninitialized')return {waiting:'tracker-uninitialized'};
  if(result.state!=='tracked')return {stop:'invalid-tracker-public-state'};
  return {bbox:pixelsBox(result.bboxPixels,frame),associationBasis:'public-tracker-selection-id',identityConfirmed:false};
 }
 if(!Array.isArray(result.detections))return {stop:'public-box-unavailable'};
 const candidates=result.detections.filter(d=>d.label===expectedClass&&Number.isFinite(d.score)&&d.score>=.25).map(d=>({bbox:normalizedBox(d.bbox),score:d.score}));
 if(frame.frameIndex!==selection.frameIndex)return {stop:'detector-has-no-continuous-subject-association'};
 const init=pixelsBox(selection.initBoxPixels,frame),matches=candidates.filter(d=>iou(d.bbox,init)>=.5);
 if(matches.length!==1)return {stop:matches.length?'ambiguous-manual-initialization':'manual-selection-not-detected'};
 return {bbox:matches[0].bbox,associationBasis:'manual-initial-frame-overlap-only',identityConfirmed:false,continuousAssociation:false};
}
