//AUTO: do not modify; written by tools/generators/itemHeaderEmitter.py
//the parameter IDs of the material types (docs/dev/internals/itemHandles.md, section 2): the paths sorted, with their numbers; ID = 1024*typeNumber + number
#ifndef MATERIALPARAMETERIDS__H
#define MATERIALPARAMETERIDS__H

#include "System/ItemParameterIDs.h"

//! the table of the parameter IDs of a material type ('SolidBasic', ...); nullptr for an unknown type
inline const ParameterIDTable* MaterialParameterIDTable(const STDstring& materialType)
{
    static const ParameterIDEntry entriesSolidBasic[] = {
        {"damping", 4}, {"damping.alpha", 5}, {"damping.beta", 6}, {"density", 1}, {"name", 0},
        {"plasticity", 10}, {"plasticity.hardeningModulus", 12}, {"plasticity.yieldStress", 11},
        {"poissonsRatio", 3}, {"thermalExpansion", 7}, {"thermalExpansion.coefficient", 8},
        {"thermalExpansion.referenceTemperature", 9}, {"viscoelasticity", 13},
        {"viscoelasticity.relaxationTimes", 15}, {"viscoelasticity.shearModuli", 14}, {"youngsModulus", 2},
    };
    static const ParameterIDTable tableSolidBasic = {135, "MaterialSolidBasic", 16, 16, 16, entriesSolidBasic}; //typeNumber, typeName, numberOfParameters, firstVisualizationParameter (none), numberOfEntries, entries
    static const ParameterIDEntry entriesSolidNeoHooke[] = {
        {"damping", 4}, {"damping.alpha", 5}, {"damping.beta", 6}, {"density", 1}, {"name", 0},
        {"plasticity", 10}, {"plasticity.hardeningModulus", 12}, {"plasticity.yieldStress", 11},
        {"poissonsRatio", 3}, {"thermalExpansion", 7}, {"thermalExpansion.coefficient", 8},
        {"thermalExpansion.referenceTemperature", 9}, {"viscoelasticity", 13},
        {"viscoelasticity.relaxationTimes", 15}, {"viscoelasticity.shearModuli", 14}, {"youngsModulus", 2},
    };
    static const ParameterIDTable tableSolidNeoHooke = {136, "MaterialSolidNeoHooke", 16, 16, 16, entriesSolidNeoHooke}; //typeNumber, typeName, numberOfParameters, firstVisualizationParameter (none), numberOfEntries, entries
    static const ParameterIDEntry entriesSolidMooneyRivlin[] = {
        {"bulkModulus", 4}, {"c01", 3}, {"c10", 2}, {"damping", 5}, {"damping.alpha", 6},
        {"damping.beta", 7}, {"density", 1}, {"name", 0}, {"plasticity", 11},
        {"plasticity.hardeningModulus", 13}, {"plasticity.yieldStress", 12}, {"thermalExpansion", 8},
        {"thermalExpansion.coefficient", 9}, {"thermalExpansion.referenceTemperature", 10},
        {"viscoelasticity", 14}, {"viscoelasticity.relaxationTimes", 16},
        {"viscoelasticity.shearModuli", 15},
    };
    static const ParameterIDTable tableSolidMooneyRivlin = {137, "MaterialSolidMooneyRivlin", 17, 17, 17, entriesSolidMooneyRivlin}; //typeNumber, typeName, numberOfParameters, firstVisualizationParameter (none), numberOfEntries, entries
    static const ParameterIDEntry entriesSolidUser[] = {
        {"damping", 6}, {"damping.alpha", 7}, {"damping.beta", 8}, {"density", 1}, {"name", 0},
        {"numberOfHistoryVariables", 5}, {"plasticity", 12}, {"plasticity.hardeningModulus", 14},
        {"plasticity.yieldStress", 13}, {"postNewtonUserFunction", 3}, {"stressUserFunction", 2},
        {"thermalExpansion", 9}, {"thermalExpansion.coefficient", 10},
        {"thermalExpansion.referenceTemperature", 11}, {"userParameters", 4}, {"viscoelasticity", 15},
        {"viscoelasticity.relaxationTimes", 17}, {"viscoelasticity.shearModuli", 16},
    };
    static const ParameterIDTable tableSolidUser = {138, "MaterialSolidUser", 18, 18, 18, entriesSolidUser}; //typeNumber, typeName, numberOfParameters, firstVisualizationParameter (none), numberOfEntries, entries
    if (materialType == "SolidBasic") { return &tableSolidBasic; }
    if (materialType == "SolidNeoHooke") { return &tableSolidNeoHooke; }
    if (materialType == "SolidMooneyRivlin") { return &tableSolidMooneyRivlin; }
    if (materialType == "SolidUser") { return &tableSolidUser; }
    return nullptr;
}

#endif //MATERIALPARAMETERIDS__H
