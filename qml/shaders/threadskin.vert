// A CNC thread's skin (ThreadSkinMaterial): its place across the bands, in pitches, handed on.
VARYING float vBand;
void MAIN()
{
    vBand = UV0.x;
    POSITION = MODELVIEWPROJECTION_MATRIX * vec4(VERTEX, 1.0);
}
