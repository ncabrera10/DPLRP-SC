package branchAndPriceAndCut;

import java.util.Comparator;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.BAPNode;
import columnGeneration.RoutePattern;
import columnGeneration.CG;
import parameters.GlobalParameters;

/**
 * This class enables the comparison between two BAP nodes.  This will help us select the next BAP node to explore.
 * @author nicolas.cabrera-malik
 *
 */
public class BapNodeComparator implements Comparator<BAPNode<CG, RoutePattern>>{
	public int compare(BAPNode<CG, RoutePattern> o1, BAPNode<CG, RoutePattern> o2) {
		// Best bound first (in whole requests); with the same bound, the deepest and newest node
		int order = Double.compare(BranchAndPrice.roundedBound(o1.getBound()), BranchAndPrice.roundedBound(o2.getBound()));
		if(order == 0) {
			order = Integer.compare(o2.getNodeDepth(), o1.getNodeDepth());
		}
		return order != 0 ? order : Integer.compare(o2.nodeID, o1.nodeID);
    }
}
