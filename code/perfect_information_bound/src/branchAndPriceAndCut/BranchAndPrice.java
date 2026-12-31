package branchAndPriceAndCut;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.PriorityQueue;
import java.util.Queue;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.AbstractBranchAndPrice;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.AbstractBranchCreator;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.BAPNode;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.CGListener;
import org.jorlib.frameworks.columnGeneration.colgenMain.ColGen;
import org.jorlib.frameworks.columnGeneration.io.TimeLimitExceededException;
import org.jorlib.frameworks.columnGeneration.master.OptimizationSense;
//import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;
import org.jorlib.frameworks.columnGeneration.pricing.AbstractPricingProblemSolver;

import columnGeneration.ColumnGenerationDirector;
import columnGeneration.Master;
import columnGeneration.CG;
import dataStructures.GraphManager;
import parameters.GlobalParameters;
import pricingProblem.PricingProblem;
import columnGeneration.RoutePattern;

/**
 * This class extends the abstract branch and price class.
 * It has the methods to check if a solution is integer and the main logic 
 * that will be followed while evaluating a BAP node from the queue.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public final class BranchAndPrice extends AbstractBranchAndPrice<CG,RoutePattern,PricingProblem> {

	/**
	 * This method creates a branch and price object and initializes the procedure
	 * @param modelData
	 * @param master
	 * @param pricingProblems
	 * @param solvers
	 * @param branchCreators
	 * @param objectiveInitialSolution
	 * @param initialSolution
	 */
	public BranchAndPrice(CG modelData, Master master,List<PricingProblem> pricingProblems,
			List<Class<? extends AbstractPricingProblemSolver<CG,RoutePattern,PricingProblem>>>solvers,
			List<? extends AbstractBranchCreator<CG,RoutePattern,PricingProblem>> branchCreators,
			double objectiveInitialSolution,double boundOnMasterObjective,
			List<RoutePattern> initialSolution) {
			super(modelData,master,pricingProblems,solvers,branchCreators,boundOnMasterObjective,objectiveInitialSolution);
			this.warmStart(objectiveInitialSolution, initialSolution);
			this.setNodeOrder(new BapNodeComparator()); //To be able to switch between DFS and BFS
		
	}


	private IntegerHeuristic integerHeuristic;

	/** True once the column generation of the first node has ended: only then its bound is the linear relaxation */
	private boolean rootNodeSolved = false;

	public boolean isRootNodeSolved() {
		return rootNodeSolved;
	}

	/** Number of nodes solved for each type of branching decision */
	public static final Map<String, Integer> nodesByDecision = new TreeMap<String, Integer>();

	public void setIntegerHeuristic(IntegerHeuristic integerHeuristic) {
		this.integerHeuristic = integerHeuristic;
	}

	/**
	 * This method performs the warm start: Basically we use the initial columns to generate an upper bound
	 * @param objectiveInitialSolution
	 * @param initialSolution
	 */
	public void warmStart(double objectiveInitialSolution, List<RoutePattern> initialSolution) {
		rootNode=queue.peek();
		if(rootNode.nodeID != 0)
			throw new RuntimeException("This method can only be invoked at the start of the Branch-and-Price procedure, before runBranchAndPrice is invoked");
		rootNode.addInitialColumns(initialSolution);
		this.objectiveIncumbentSolution=objectiveInitialSolution;
		this.incumbentSolution=new ArrayList<>(initialSolution);
		if(optimizationSenseMaster==OptimizationSense.MINIMIZE)
			this.upperBoundOnObjective=objectiveInitialSolution;
		else
			this.lowerBoundOnObjective=objectiveInitialSolution;
	}

	/**
	 * This method is supposed to generate an initial solution. In this case,
	 * from the start we have one that applies to all BAP nodes.
	 * Thus, we return an empty list.
	 */
	@Override
	protected List<RoutePattern> generateInitialFeasibleSolution(BAPNode<CG, RoutePattern> node) {
		
		// The library removes the artificial routes from the children: without them, a node may have no solution at all
		List<RoutePattern> artificial = new ArrayList<RoutePattern>();
		for(RoutePattern column : rootNode.getInitialColumns()) {
			if(column.isArtif) {
				artificial.add(column);
			}
		}
		return artificial;
	}

	/**
	 * This method checks if a solution is integer.
	 * If the solution is integer it returns TRUE.
	 * If the solution is not integer:
	 * 	it first adds all the columns generated at the BAP node to the pool of paths
	 * 	it returns FALSE.
	 */
	@Override
	protected boolean isIntegerNode(BAPNode<CG, RoutePattern> node) {
		
		// We first assume that the current node is integer:
		
		boolean isInteger = true;
		
		// We check every route in the solution (to see if we can prove our assumption wrong:
		
		int[] num_times = new int[GraphManager.number_customers];
		
		for(RoutePattern column : node.getSolution()) {
			
			// Record the number of times each customer was visited in the route:
			
			for(int i=0; i<column.yieldVector.length;i++) {
				num_times[i] += column.yieldVector[i];
			}
						
			// We check if the column has a value lower than 1:
			
			if(column.value < 1 -Math.pow(10,-GlobalParameters.PRECISION)) {
				
				//Add the columns we generated to the initial solution columns (For the children nodes)
				
				List<RoutePattern> routesToAdd = new ArrayList<RoutePattern>();
				for(RoutePattern route : master.getColumns(pricingProblems.get(0))) {
					if(!node.getInitialColumns().contains(route)) {
						routesToAdd.add(route);
					}
				}
				node.addInitialColumns(routesToAdd);
				return(false);
			}
		}
		for(int i = 0;i < GraphManager.number_customers; i++) {
			if(num_times[i] > 1) {
				return(false);
			}
			
		}
		
		return isInteger;
	}

	/**
	 * Smallest whole number that the objective can take, given a bound. The tolerance is larger than that of
	 * the pricing (0.0001 per route), so that a bound of -20.9999 also counts as -21.
	 */
	public static double roundedBound(double bound) {
		return Math.ceil(bound - 0.001);
	}

	@Override
	protected boolean nodeCanBePruned(BAPNode<CG, RoutePattern> node) {
		return roundedBound(node.getBound()) >= this.upperBoundOnObjective - 0.001;
	}

	/**
	 * The objective of a real solution is never positive: if it is, the node needs artificial routes.
	 */
	@Override
	protected boolean isInfeasibleNode(BAPNode<CG, RoutePattern> node) {
		return node.getObjective() > 0.001;
	}

	/**
	 * This method solves the CG procedure at a BAP node.
	 */
	@Override
	protected void solveBAPNode(BAPNode<CG, RoutePattern> bapNode, long timeLimit) throws TimeLimitExceededException {
		ColGen<CG, RoutePattern, PricingProblem> cg = null;
		try {
			
			// Initializes the stabilized column generation object:
			
			cg = new ColumnGenerationDirector(dataModel, (Master) master, pricingProblems.get(0), solvers, bapNode.getInitialColumns(), objectiveIncumbentSolution, bapNode.getBound(),pricingProblems); //Solve the node
			for(CGListener listener : columnGenerationEventListeners) cg.addCGEventListener(listener);
			
			// Adds the cuts created/included by the parent node:
			
			master.addCuts(bapNode.getInitialInequalities());
			
			// Re-starts the cut iteration identifier
			
			CG.cutIterationAtCurrentBAPNode = 0;
			CG.bapNodeID = bapNode.nodeID;
			CG.bapParentNodeID = bapNode.getParentID();
			CG.bapDepthNode = bapNode.getNodeDepth();
			
			// Solves the CG: we can impose a time limit..
			
			cg.solve(timeLimit);
			
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				for(RoutePattern column:cg.getSolution()) {
					System.out.println(column);
				}
			}
			
			
		}finally{
			//Update statistics
			if(cg != null) {
				((ColumnGenerationDirector) cg).releaseThreads();
				timeSolvingMaster += cg.getMasterSolveTime();
				timeSolvingPricing += cg.getPricingSolveTime();
				totalNrIterations += cg.getNumberOfIterations();
				totalGeneratedColumns += cg.getNrGeneratedColumns();
				notifier.fireFinishCGEvent(bapNode, cg.getBound(), cg.getObjective(), cg.getNumberOfIterations(), cg.getMasterSolveTime(), cg.getPricingSolveTime(), cg.getNrGeneratedColumns());
			}
		}
		

		//Store the solution found:
		
		bapNode.storeSolution(cg.getObjective(), cg.getBound(), cg.getSolution(), cg.getCuts());
		rootNodeSolved = true; // The first node is always solved before the others
		
		nodesByDecision.merge(bapNode.nodeID == 0 ? "Root" : bapNode.getBranchingDecision().getClass().getSimpleName(), 1, Integer::sum);
		integerHeuristic.runAfterNode(bapNode);
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("Node "+bapNode.nodeID+" depth "+bapNode.getNodeDepth()+" bound "+bapNode.getBound()+" best "+this.upperBoundOnObjective
					+" waiting "+queue.size()+" decision "+(bapNode.nodeID == 0 ? "root" : bapNode.getBranchingDecision()));
		}
	}

	/**
	 * This method sets the exploration order
	 * @param comparator
	 */
	public void setNodeOrder(Comparator<BAPNode<CG,RoutePattern>> comparator) {
		Queue<BAPNode<CG,RoutePattern>> newQueue=new PriorityQueue<>(comparator);
		newQueue.addAll(queue);
		this.queue=newQueue;
	}

	/**
	 * Returns the lower bound (taking into account all the nodes we have explored so far).
	 * @return
	 */
	public double getLowerBoundOnObjective() {
		return(this.lowerBoundOnObjective);
	}
	
	/**
	 * Returns the upper bound (taking into account all the nodes we have explored so far).
	 * @return
	 */
	public double getUpperBoundOnObjective() {
		return(this.upperBoundOnObjective);
	}

	/**
	 * This method updates the incumbent solution
	 * @param objectiveValue
	 * @param solution
	 */
	public void updateIncumbent(double objectiveValue, List<RoutePattern> solution){
        this.objectiveIncumbentSolution = objectiveValue;
        this.upperBoundOnObjective = objectiveValue;
        this.incumbentSolution = solution;
    }
	
	
}
