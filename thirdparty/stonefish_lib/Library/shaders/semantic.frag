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

#version 330

in vec4 fragPos;
in float logz;

layout(location = 0) out uint classOut;     // ground truth class
layout(location = 1) out uint predictedOut; // class predicted for the whole object (after class confusion)

uniform float FC;
uniform uint classId;
uniform uint predictedId;

void main()
{	
	//Logarithmic z-buffer correction
	gl_FragDepth = log2(logz) * FC;
    classOut = classId;
    predictedOut = predictedId;
}
