package columnGeneration;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.Map;

import org.jorlib.frameworks.columnGeneration.master.MasterData;
import org.jorlib.frameworks.columnGeneration.util.OrderedBiMap;

import com.gurobi.gurobi.GRBConstr;
import com.gurobi.gurobi.GRBModel;
import com.gurobi.gurobi.GRBVar;
import pricingProblem.PricingProblem;

/**
 * Data container for the master problem.
 */

/**
 * Note: data originating from the MP (e.g., its variables) may be required by other classes. A shared 
 * object which extends AbstractMasterData is created for this purpose in the buildModel method of the 
 * MP. For the CuttingStock we only store the variables in this object.  
 */


public final class CGMasterData extends MasterData<CG, RoutePattern, PricingProblem, GRBVar>{

	/** Mapping of the Subtour inequalities to constraints in the Gurobi model **/
	public final Map<SubsetRowInequality, GRBConstr> subsetRowInequalities;
	
	/** Gurobi model **/
	public final GRBModel model;
	
	/**
	 * List of routes in the current solution to the master problem
	 */
	public ArrayList<RoutePattern> currentSolution;
	
	public CGMasterData(GRBModel model,Map<PricingProblem, OrderedBiMap<RoutePattern, GRBVar>> varMap) {
		super(varMap);
		subsetRowInequalities=new LinkedHashMap<>();
		this.model=model;
	}

	@Override
	public void addColumn(RoutePattern column, GRBVar variable) {
		if(varMap.get(column.associatedPricingProblem).containsKey(column))
			throw new RuntimeException("Duplicate column has been generated for pricing problem: "+column.associatedPricingProblem.toString()+"! This column already exists and by definition should not have negative reduced cost: "+column+" - "+varMap.get(column.associatedPricingProblem).get(column));
		else
			varMap.get(column.associatedPricingProblem).put(column, variable);
	}
	
	
}
