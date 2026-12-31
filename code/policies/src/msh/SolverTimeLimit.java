package msh;

import com.gurobi.gurobi.*;
import parameters.GlobalParameters;

/**
 * Time limit of the models solved during a decision
 */
public class SolverTimeLimit {
	
	  /**
	   * Limits the time of a model solved during a decision to MSH_ASSEMBLY_TIME_REOPT_LIMIT seconds.
	   */
	  public static void setTimeLimit(GRBModel model) throws GRBException {
		  model.set(GRB.DoubleParam.TimeLimit,GlobalParameters.MSH_ASSEMBLY_TIME_REOPT_LIMIT);
	  }
	  
	  /**
	   * Checks if the solver found a solution, and reports when it stopped at the time limit
	   */
	  public static boolean foundSolution(GRBModel model) throws GRBException {
		  int number_solutions = model.get(GRB.IntAttr.SolCount);
		  if(model.get(GRB.IntAttr.Status) == GRB.TIME_LIMIT) {
			  System.out.println("Solver stopped at the time limit. Solutions found: "+number_solutions);
		  }
		  return number_solutions > 0;
	  }
}
