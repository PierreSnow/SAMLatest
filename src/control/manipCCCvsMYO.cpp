#include "manipCCCvsMYO.h"

ManipCCCvsMYO::ManipCCCvsMYO(std::shared_ptr<SAM::Components> robot) : ThreadedLoop("Manip CCC vs Myo", 0.01),
                                                                        robot_(robot)
{
    //TODO: Ajouter les sécurités vérification
}

Mani