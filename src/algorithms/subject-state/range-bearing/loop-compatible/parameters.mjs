// CT2 preregistered global configurations. No route/profile/seed input.
export const CONFIGURATIONS=Object.freeze({
 K0:Object.freeze({q:.01,rangeFallbackStd:.2,positionFloorStd:.01,initialVelocityVariance:.25,maxSpeed:5}),
 K1:Object.freeze({q:.1,rangeFallbackStd:.2,positionFloorStd:.01,initialVelocityVariance:.25,maxSpeed:5}),
 K2:Object.freeze({q:1,rangeFallbackStd:.2,positionFloorStd:.01,initialVelocityVariance:.25,maxSpeed:5})
});
export const SELECTED_CONFIGURATION='K0'; // Selected once by registered seed101 offline rule; frozen before closed loop.
