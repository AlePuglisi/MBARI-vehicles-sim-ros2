/*    
    This file is a part of Stonefish.

    Stonefish is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    Stonefish is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/


/*
    Labels of the smoke plumes in the segmentation image: where the accumulated opacity of the smoke
    exceeds 0.5, the id of the plume replaces the id of the object behind it.
*/

#version 330

layout(location = 0) out uint fragId;

uniform sampler2D texPlume;    // accumulated opacity
uniform usampler2D texPlumeId; // ids of the nearest plume

void main()
{
    ivec2 pix = ivec2(gl_FragCoord.xy);
    if(texelFetch(texPlume, pix, 0).r <= 0.5)
        discard;
    fragId = texelFetch(texPlumeId, pix, 0).r;
}
