package branchAndPriceAndCut;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.branchingDecisions.BranchingDecision;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.CG;
import columnGeneration.RoutePattern;
import dataStructures.GraphManager;

/**
 * Branching decision for a walking arc i_j that is used: forbids every arc that cannot be in the same solution.
 * There are two cases, because several walks can start at the same parking stop:
 * the worker walks from i to serve j, or walks back from i to the car, parked at j.
 */
public final class ForbidArcs implements BranchingDecision<CG,RoutePattern>{

	private final String name;
	
	/** Forbidden arcs: tail, head, and 0 (driving) or 1 (walking) */
	private final List<int[]> arcs = new ArrayList<int[]>();
	private final Set<String> steps = new HashSet<String>();

	private ForbidArcs(String name) {
		this.name = name;
	}

	/** The worker walks from i to serve j: j is not a parking stop and has no other arrival. */
	public static ForbidArcs walkToServe(int i, int j) {
		ForbidArcs decision = new ForbidArcs("Walk from "+i+" to serve "+j);
		for(int k = 0;k <= GraphManager.number_customers+1;k++) {
			if(k != j) {
				decision.forbid(k, j, 0);
				decision.forbid(j, k, 0);
				if(k != i) {
					decision.forbid(k, j, 1);
				}
			}
		}
		return decision;
	}

	/** The worker walks from i back to the car at j: i is not a parking stop and has no other departure. */
	public static ForbidArcs walkBack(int i, int j) {
		ForbidArcs decision = new ForbidArcs("Walk back from "+i+" to "+j);
		for(int k = 0;k <= GraphManager.number_customers+1;k++) {
			if(k != i) {
				decision.forbid(k, i, 0);
				decision.forbid(i, k, 0);
				if(k != j) {
					decision.forbid(i, k, 1);
				}
			}
		}
		return decision;
	}

	private void forbid(int tail, int head, int mode) {
		arcs.add(new int[] {tail, head, mode});
		steps.add("("+tail+(mode == 0 ? "-" : "_")+head+")");
	}

	/** Changes the number of times that the pricing forbids each arc: 1 to apply the decision, -1 to undo it. */
	public void apply(int change) {
		for(int[] arc : arcs) {
			CG.isForbidden[arc[0]][arc[1]][arc[2]] += change;
		}
	}

	@Override
	public boolean columnIsCompatibleWithBranchingDecision(RoutePattern column) {
		if(!column.isArtif) {
			for(String step : column.route.split(";")) {
				if(steps.contains(step)) {
					return false;
				}
			}
		}
		return true;
	}

	@Override
	public boolean inEqualityIsCompatibleWithBranchingDecision(AbstractInequality inequality) {
		return true;
	}

	@Override
	public String toString() {
		return name;
	}
}
