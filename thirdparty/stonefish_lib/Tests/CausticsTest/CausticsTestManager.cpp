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
//
//  CausticsTestManager.cpp
//  CausticsTest
//

#include "CausticsTestManager.h"

#include <core/GraphicalSimulationApp.h>
#include <core/ScenarioParser.h>
#include <graphics/OpenGLTrackball.h>
#include <utils/SystemUtil.hpp>

CausticsTestManager::CausticsTestManager(sf::Scalar stepsPerSecond)
    : SimulationManager(stepsPerSecond, sf::Solver::SI, sf::CollisionFilter::EXCLUSIVE)
{
}

void CausticsTestManager::BuildScenario()
{
    //The caustics are enabled in the scenario file: <ocean><caustics enabled="true" intensity="1.0"/></ocean>
    //They can be toggled at runtime with the checkbox in the "Ocean" panel of the HUD.
    sf::ScenarioParser parser(this);
    bool success = parser.Parse(sf::GetDataPath() + "caustics_test.scn");
    parser.SaveLog("caustics_test.log");
    if(!success)
        cCritical("Scenario parser: Parsing failed!");

    //Move the view underwater, above the ramp
    static_cast<sf::GraphicalSimulationApp*>(sf::SimulationApp::GetApp())->GetTrackball()->MoveCenter(glm::vec3(8.f, 0.f, 5.f));
}
