// One pitch of a thread as light and shade (ThreadSkinMaterial): the lit flank rising to the crest, a sharp edge,
// the shadowed flank, darkest at the root. White and black at part strength, premultiplied, over the face.
VARYING float vBand;
void MAIN()
{
    float t = fract(vBand);
    float w = max(fwidth(vBand), 1e-4);
    float e = clamp(w, 0.01, 0.2);
    float lit = smoothstep(0.0, 0.42, t) * (1.0 - smoothstep(0.5 - e, 0.5 + e, t));
    float shade = smoothstep(0.5 - e, 0.5 + e, t) * (0.55 + 0.45 * smoothstep(0.75, 0.97, t)) * (1.0 - smoothstep(1.0 - e, 1.0, t));
    // bands under about 4 pixels fade out rather than shimmer
    float fade = 1.0 - smoothstep(0.15, 0.3, w);
    float white = lit * lightness * fade, black = shade * darkness * fade;
    // premultiplied: white over, then black over it
    FRAGCOLOR = vec4(vec3(white * (1.0 - black)), white + black - white * black);
}
