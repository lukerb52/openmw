#ifndef OPENMW_MWRENDER_JIGGLEAUTORIG_H
#define OPENMW_MWRENDER_JIGGLEAUTORIG_H

namespace osg
{
    class Group;
    class Node;
}

namespace MWRender::JiggleAutoRig
{
    // Rig newly attached body parts in the original skeleton's rest frame.
    void run(osg::Group& root, const osg::Node& restSkeleton);
}

#endif
